// TEMPORARY: compares the register accesses with those of gp100-cuda-580 (d86decdd), the code that
// ran on the cards. Every difference must be one of `WANTED`, or the test fails. The whole report
// goes to the log of the job, also when the tests pass.
extern crate std;
use super::gp100_secure_boot::{
    card::{with_images, Card, Wrong, BOOT_VECTOR, FECS, GPCCS, PMU, VRAM},
    firmware::PmuFirmware,
    *,
};
use crate::gpu::{gp100_old as old, pmu_fbq::Transport, registers::RegisterIo, stage::GPU_IS_LOST};
use nv_rs_abi::NvStatus;
use std::{
    boxed::Box,
    collections::BTreeMap,
    format,
    string::String,
    sync::atomic::{AtomicUsize, Ordering},
    time::{Duration, Instant},
    vec,
    vec::Vec,
};

struct Traced {
    card: Card,
    trace: Vec<(bool, u32, u32)>,
    fail_write: Option<usize>,
    fail_read: Option<(u32, usize)>,
    fail_times: usize,
    seen: BTreeMap<u32, usize>,
    writes: usize,
    reads: usize,
    /// Every access, if asked for.
    whole: Option<Vec<(bool, u32, u32)>>,
}

impl Traced {
    fn of(case: &Case, fail_times: usize) -> Self {
        let mut card = Card::new();
        (case.change)(&mut card);
        Self {
            card,
            trace: Vec::new(),
            fail_write: case.fail_write,
            fail_read: case.fail_read,
            fail_times,
            seen: BTreeMap::new(),
            writes: 0,
            reads: 0,
            whole: Some(Vec::new()),
        }
    }
}

/// The second set of the hub MMU's debug registers, which only the new code uses.
fn copy(register: u32) -> bool {
    matches!(register, 0x1f_ac80 | 0x1f_acc4 | 0x1f_acc8 | 0x1f_accc)
}

fn pramin(register: u32) -> bool {
    (0x70_0000..0x80_0000).contains(&register)
}

impl RegisterIo for Traced {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        let result = self.read_traced(register);
        if let Some(whole) = &mut self.whole {
            whole.push((false, register, result.unwrap_or(0xffff_0000)));
        }
        result
    }
    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if let Some(whole) = &mut self.whole {
            whole.push((true, register, value));
        }
        self.write_traced(register, value)
    }
}

impl Traced {
    fn read_traced(&mut self, register: u32) -> Result<u32, NvStatus> {
        if copy(register) {
            return self.card.read32(register);
        }
        if !pramin(register) {
            self.reads += 1;
            let nth = self.seen.entry(register).or_default();
            *nth += 1;
            if let Some((bad, first)) = self.fail_read {
                if bad == register && (first..first + self.fail_times).contains(nth) {
                    self.trace.push((false, register, 0xffff_0000));
                    return Err(GPU_IS_LOST);
                }
            }
        }
        let value = self.card.read32(register)?;
        self.trace.push((false, register, value));
        Ok(value)
    }
    fn write_traced(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if copy(register) {
            return self.card.write32(register, value);
        }
        self.trace.push((true, register, value));
        if !pramin(register) {
            self.writes += 1;
            if self.fail_write == Some(self.writes) {
                return Err(GPU_IS_LOST);
            }
        }
        self.card.write32(register, value)
    }
}

impl Host for Traced {
    fn delay_us(&mut self, us: u32) {
        self.card.delay_us(us)
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.card.monotonic_ns()
    }
    fn tick(&mut self) {
        self.card.tick()
    }
    fn note(&mut self, code: u32, value: u32) {
        self.card.note(code, value)
    }
}
impl old::Host for Traced {
    fn delay_us(&mut self, us: u32) {
        self.card.delay_us(us)
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.card.monotonic_ns()
    }
    fn tick(&mut self) {
        self.card.tick()
    }
    fn note(&mut self, code: u32, value: u32) {
        self.card.note(code, value)
    }
}

macro_rules! host {
    ($($module:ident),*) => {$(
        impl super::$module::Host for Traced {
            fn delay_us(&mut self, us: u32) {
                self.card.delay_us(us)
            }
            fn monotonic_ns(&mut self) -> u64 {
                self.card.monotonic_ns()
            }
            fn tick(&mut self) {
                self.card.tick()
            }
            fn note(&mut self, code: u32, value: u32) {
                self.card.note(code, value)
            }
        }
    )*};
}
host!(gp100_prev, gp100_last, gp100_third);

type Change = Box<dyn Fn(&mut Card) + Send + Sync>;

struct Case {
    name: String,
    change: Change,
    /// Between start and stop.
    between: Option<Change>,
    fail_write: Option<usize>,
    fail_read: Option<(u32, usize)>,
    /// 0 old against new; 1 a voltage register fails once: new against the good case; 2 it fails
    /// twice for the new code, once for the old.
    mode: u32,
    /// 0 stop, 1 stop without an image, 2 stop_after_failure, 3 check_in_use and stop
    way: u32,
}

/// What the new code does otherwise on purpose.
#[rustfmt::skip]
const WANTED: [(&str, &str); 17] = [
    ("enables", "NV_PMC_ENABLE is put back at the end, also when GR and PFIFO were not reset"),
    ("window", "the PRAMIN window is put back after a write that failed"),
    ("again", "a start or stop that did not put everything back is tried again"),
    ("fecs", "the FECS mailbox is read once more for each method, so this read is another one"),
    ("status", "the error of a register is returned, not that of the PMU's firmware"),
    ("bounds", "a region whose bounds do not read counts as protected"),
    ("unreadable", "a voltage that does not read is no changed one, and all are read"),
    ("compared", "a PMU that was not stopped still runs, so its voltage is compared first"),
    ("engine", "a card without a graphics engine is refused before anything is written"),
    ("index", "a region register that does not read ends the start before any write"),
    ("clock", "a clock register that does not read is a fault and no doubt about the firmware"),
    ("free", "the unload image does not run again once the region is free, only the reset does"),
    ("image", "a missing unload image is the error that counts; the failed reset has a note of its own"),
    ("gone", "after a failure the chip id is read, to see whether the card still answers"),
    ("waits", "the waits for the bus flush and FECS compare the voltage in each pass without an answer"),
    ("buffers", "the MMU's debug buffers go back only once the PMU is stopped"),
    ("fecs on", "after a reset of GR that failed the unload image does not run and the MMU's buffers stay; the next stop does both"),
];

struct Seen {
    /// The session still needed a stop: after the start, and after the first stop.
    needs: (bool, bool),
    trace: Vec<(bool, u32, u32)>,
    notes: Vec<(u32, u32)>,
    results: String,
    /// What a second stop does: its result, the marks after it, how many writes. The rest of this
    /// is of the start and the first stop.
    second: String,
    writes: usize,
    reads: usize,
}

fn run_one(case: &Case, new_code: bool) -> Seen {
    let mut card = Card::new();
    (case.change)(&mut card);
    let mut host = Traced {
        card,
        trace: Vec::new(),
        fail_write: case.fail_write,
        fail_read: case.fail_read,
        fail_times: if new_code && case.mode == 2 { 2 } else { 1 },
        seen: BTreeMap::new(),
        writes: 0,
        reads: 0,
        whole: None,
    };
    let mut transport = Transport::default();
    let (results, second, (accesses, noted), needs) = with_images(|layout, images| {
        let init_new = |host: &mut Traced| Ok(host.write32(0x40_0500, 0x1_0001)?);
        if new_code {
            let mut session = Session::default();
            let firmware = PmuFirmware {
                boot_vector: BOOT_VECTOR,
                transport: &mut transport,
            };
            let a = start(&mut host, &mut session, layout, images, firmware, init_new);
            if let Some(between) = &case.between {
                between(&mut host.card);
            }
            let flags = (session.still_protected(), session.distrusted());
            let needed = a.is_err() && session.needs_stop();
            let unload = Some(images.unload);
            let b = match case.way {
                0 => stop(&mut host, &mut session, unload),
                1 => stop(&mut host, &mut session, None),
                2 => stop_after_failure(&mut host, &mut session, unload),
                _ => {
                    check_in_use(&mut host, &mut session).and(stop(&mut host, &mut session, unload))
                }
            };
            let after = (session.still_protected(), session.distrusted());
            let needs = (needed, session.needs_stop());
            let mark = (host.trace.len(), host.card.notes.len());
            let writes = host.writes;
            let c = stop(&mut host, &mut session, unload);
            let last = (session.still_protected(), session.distrusted());
            let writes = host.writes - writes;
            (
                format!("{a:?} {flags:?} {b:?} {after:?}"),
                format!("{c:?} {last:?}, {writes} writes"),
                mark,
                needs,
            )
        } else {
            let init_old = |host: &mut Traced| Ok(host.write32(0x40_0500, 0x1_0001)?);
            let place = old::Layout::with_pmu_firmware(VRAM).unwrap();
            let mut tables = vec![0; place.table_bytes()];
            place.page_tables(&mut tables).unwrap();
            assert!(tables == images.tables);
            assert_eq!(place.wpr(), layout.wpr());
            let unload = old::Unload {
                image: images.unload.bytes,
                firmware: images.unload.firmware,
            };
            let old_images = old::Images {
                region: images.region,
                tables: &tables,
                load: images.load.bytes,
                load_firmware: images.load.firmware,
                unload,
            };
            let firmware = old::PmuFirmware {
                boot_vector: BOOT_VECTOR,
                transport: &mut transport,
            };
            let mut session = old::Session::default();
            let host = &mut host;
            let a = old::start(
                host,
                &mut session,
                place,
                &old_images,
                Some(firmware),
                init_old,
            );
            if let Some(between) = &case.between {
                between(&mut host.card);
            }
            let flags = (session.still_protected(), session.distrusted());
            let b = match case.way {
                0 => old::stop(host, &mut session, Some(unload)),
                1 => old::stop(host, &mut session, None),
                2 => old::stop_after_failure(host, &mut session, Some(unload)),
                _ => old::check_in_use(host, &mut session).and(old::stop(
                    host,
                    &mut session,
                    Some(unload),
                )),
            };
            let after = (session.still_protected(), session.distrusted());
            let mark = (host.trace.len(), host.card.notes.len());
            let writes = host.writes;
            let c = old::stop(host, &mut session, Some(unload));
            let last = (session.still_protected(), session.distrusted());
            let writes = host.writes - writes;
            (
                format!("{a:?} {flags:?} {b:?} {after:?}"),
                format!("{c:?} {last:?}, {writes} writes"),
                mark,
                (false, false),
            )
        }
    });
    host.trace.truncate(accesses);
    let mut notes = host.card.notes;
    notes.truncate(noted);
    for note in &mut notes {
        if note.0 == 0x4c47_0350 {
            note.0 = note::STOP_FAILURES;
        }
    }
    // The old code does not have these.
    let only_new = [note::PMU_CLOCK_WORDS, note::REPLY_COPY, note::UNLOAD_RESET];
    notes.retain(|note| !only_new.contains(&note.0));
    Seen {
        needs,
        trace: host.trace,
        notes,
        results,
        second,
        writes: host.writes,
        reads: host.reads,
    }
}

/// The old code ran the unload image twice, the new one once: the region was free after the first.
fn image_left_out(was: &Seen, now: &Seen) -> bool {
    let tries = |seen: &Seen| {
        let notes = seen.notes.iter();
        notes.filter(|note| note.0 == note::UNLOAD_RESULT).count()
    };
    (tries(was), tries(now)) == (2, 1)
}

/// The hub MMU's debug registers.
fn hub(register: u32) -> bool {
    matches!(register, 0x10_0c80 | 0x10_0cc4 | 0x10_0cc8 | 0x10_0ccc)
}

/// Whether the first reset of the PMU in a stop failed.
fn not_stopped(seen: &Seen) -> bool {
    let mut notes = seen.notes.iter();
    notes.any(|note| note.0 == note::STOP_FAILURES && note.1 & 0x20 != 0)
}

/// The new code did not run the unload image, because the reset of GR had failed, and the next stop
/// released the region.
fn fecs_on(was: &Seen, now: &Seen) -> bool {
    let ran = |seen: &Seen| {
        let mut notes = seen.notes.iter();
        notes.any(|note| note.0 == note::UNLOAD_RESULT)
    };
    let failures = |seen: &Seen| {
        let mut notes = seen.notes.iter().rev();
        notes
            .find(|note| note.0 == note::STOP_FAILURES)
            .map(|note| note.1)
    };
    ran(was)
        && !ran(now)
        && failures(was) == Some(1)
        && failures(now) == Some(1 | 1 << 1 | 1 << 3)
        && now.second.starts_with("Ok(()) (false, false)")
}

/// Whether the PMU was not reset between its last start and the write number `at`.
fn may_run(writes: &[(u32, u32)], at: usize) -> bool {
    let mut before = writes[..at].iter().rev();
    let last = before.find(|write| [(0x10_a100, 2), (0x10_a014, u32::MAX)].contains(write));
    last == Some(&(0x10_a100, 2))
}

/// `writes` without those that put the hub MMU's debug buffers back, and those: the first group
/// that `start` makes stays. Each has the number of other writes before it.
#[allow(clippy::type_complexity)]
fn split_buffers(writes: &[(u32, u32)]) -> (Vec<(u32, u32)>, Vec<(usize, (u32, u32))>) {
    let (mut others, mut buffers, mut groups) = (Vec::new(), Vec::new(), 0);
    for (at, write) in writes.iter().enumerate() {
        groups += usize::from(hub(write.0) && (at == 0 || !hub(writes[at - 1].0)));
        if hub(write.0) && groups > 1 {
            buffers.push((others.len(), *write));
        } else {
            others.push(*write);
        }
    }
    (others, buffers)
}

/// The writes of a stop that does not know at first that nothing runs on the PMU: its reset failed,
/// there was none since the ACR was started, or an earlier call made it. The buffers go back later,
/// with the same values, or not at all, and then the note says so. Everything else is as before.
fn explain_late_buffers(
    case: &Case,
    was: &Seen,
    now: &Seen,
    a: &[(u32, u32)],
    b: &[(u32, u32)],
) -> Result<Vec<&'static str>, usize> {
    let ((a, old), (b, new)) = (split_buffers(a), split_buffers(b));
    let mut reasons = explain_writes(case, was, now, &a, &b)?;
    let left_out = now
        .notes
        .iter()
        .any(|note| note.0 == note::STOP_FAILURES && note.1 & 2 != 0);
    let later = old.len() == new.len()
        && old.iter().zip(&new).all(|(old, new)| old.1 == new.1)
        // After the last reset of the PMU. Only the last comparison may make one more, and only
        // after a voltage that changed in an earlier call.
        && new.iter().all(|new| {
            let resets = b[new.0..].iter().filter(|write| write.0 == 0x10_a014);
            let compared = case.name == "way 3, voltage";
            resets.count() == usize::from(compared) && !may_run(&b, new.0)
        });
    if old.is_empty() || !(later || new.is_empty() && left_out) {
        return Err(0);
    }
    // The session says that the ACR ran two writes before it is started.
    let nearly = case.fail_write.is_some_and(|at| [530, 531].contains(&at));
    if !(not_stopped(now) || case.way == 3 || nearly || may_run(&a, old[0].0)) {
        return Err(old[0].0);
    }
    reasons.push("buffers");
    Ok(reasons)
}

/// The reasons for which `now` has other writes than `was`, or where they part for no known one.
fn explain_writes(
    case: &Case,
    was: &Seen,
    now: &Seen,
    a: &[(u32, u32)],
    b: &[(u32, u32)],
) -> Result<Vec<&'static str>, usize> {
    if case.name == "22714 = 7" && b.iter().all(|write| write.0 == 0x10_0cd4) {
        return Ok(vec!["engine"]);
    }
    let compared = now
        .notes
        .iter()
        .any(|note| [note::VOLTAGE_CHANGED, note::VOLTAGE_UNREADABLE].contains(&note.0));
    // The registers that a reset of the PMU writes.
    let reset = [0x200, 0x10_a048, 0x10_a014, 0x10_a040, 0x10_a084];
    let mut reasons = Vec::new();
    let (mut i, mut j) = (0, 0);
    while i < a.len() || j < b.len() {
        if i < a.len() && j < b.len() && a[i] == b[j] {
            (i, j) = (i + 1, j + 1);
            continue;
        }
        // What the old code did more is one whole run of the image, and the rest is the same.
        if image_left_out(was, now) && a.len() - i > b.len() - j {
            let rest = a.len() - (b.len() - j);
            let runs = a[i..rest].iter().filter(|write| **write == (0x10_a100, 2));
            if a[rest..] == b[j..] && runs.count() == 1 {
                reasons.push("free");
                break;
            }
        }
        if i == a.len() && now.needs.0 && b[j..].len() > 1 {
            reasons.push("again");
            break;
        }
        // Only resets of the PMU, and the regions are read.
        let only = |write: &(u32, u32)| reset.contains(&write.0) || write.0 == 0x10_0cd4;
        if fecs_on(was, now) && b[j..].iter().all(only) {
            reasons.push("fecs on");
            break;
        }
        match b.get(j) {
            Some((0x200, 0x4c00_312d)) if j > 0 && b[j - 1].0 == 0x10_0cd4 => {
                reasons.push("enables");
                j += 1;
            }
            Some((0x1700, 0x3_fff0)) if case.fail_write.is_some() => {
                reasons.push("window");
                j += 1;
            }
            Some(write) if compared && reset.contains(&write.0) => {
                reasons.push("compared");
                j += 1;
            }
            _ if case.fail_read.is_some_and(|read| read.0 == 0x40_9800) => return Ok(vec!["fecs"]),
            _ => return Err(i),
        }
    }
    reasons.dedup();
    Ok(reasons)
}

fn explain_notes(case: &Case, was: &Seen, now: &Seen) -> Result<Vec<&'static str>, usize> {
    let (a, b) = (&was.notes, &now.notes);
    let unreadable = |note: &(u32, u32)| note.0 == note::VOLTAGE_UNREADABLE;
    let of_voltage = |note: &(u32, u32)| unreadable(note) || note.0 == note::VOLTAGE_CHANGED;
    let mut reasons = Vec::new();
    let (mut i, mut j) = (0, 0);
    while i < a.len() || j < b.len() {
        if i < a.len() && j < b.len() && a[i] == b[j] {
            (i, j) = (i + 1, j + 1);
            continue;
        }
        if case.name == "22714 = 7" {
            return Ok(vec!["engine"]);
        }
        if case.name == "137190 = badf1100" {
            return Ok(vec!["clock"]);
        }
        if case.fail_read.is_some_and(|read| read.0 == 0x40_9800) {
            return Ok(vec!["fecs"]);
        }
        if i == a.len() && (now.needs.0 || now.needs.1) {
            reasons.push("again");
            break;
        }
        if fecs_on(was, now) {
            let bounds = note::WPR_BEFORE_AFTER..note::WPR_BEFORE_AFTER + 8;
            let readouts = note::READOUTS..note::READOUTS + 14;
            let only = |code| {
                bounds.contains(&code) || readouts.contains(&code) || code == note::STOP_FAILURES
            };
            if b[j..].iter().all(|note| only(note.0)) {
                reasons.push("fecs on");
                break;
            }
        }
        match (a.get(i), b.get(j)) {
            // No unload image, and the PMU does not reset.
            (
                Some((note::UNLOAD_RESULT, 0xffff_fffb)),
                Some((note::UNLOAD_RESULT, 0xffff_ffea)),
            ) if case.way == 1 => {
                reasons.push("image");
                (i, j) = (i + 1, j + 1);
            }
            (Some((note::ACR_MAILBOX | note::UNLOAD_RESULT, _)), Some((next, _)))
                if image_left_out(was, now) && *next == note::WPR_BEFORE_AFTER =>
            {
                reasons.push("free");
                i += 1;
            }
            // On the driver's side, GPU_IS_LOST or the queue's own number for it.
            (Some((old, 0x1_000f)), Some((new, 0x1_ffff))) if old == new => {
                reasons.push("status");
                (i, j) = (i + 1, j + 1);
            }
            // The error of the failed step: -71, the firmware's, or -5, the register's.
            (Some((note::FAILED_ERROR, old)), Some((note::FAILED_ERROR, new)))
                if case.fail_read.is_some() && (*old as i32, *new as i32) == (-71, -5) =>
            {
                reasons.push("status");
                (i, j) = (i + 1, j + 1);
            }
            (Some((note::VOLTAGE_CHANGED, old)), Some(new))
                if unreadable(new) && (*old == new.1 || *old == u32::MAX) =>
            {
                reasons.push("unreadable");
                (i, j) = (i + 1, j + 1);
            }
            (_, Some(new)) if of_voltage(new) => {
                reasons.push(if unreadable(new) {
                    "unreadable"
                } else {
                    "compared"
                });
                j += 1;
            }
            // Bit 7 instead of bit 6.
            (Some((note::STOP_FAILURES, old)), Some((note::STOP_FAILURES, new)))
                if old ^ new == 0xc0 && new & 0x80 != 0 =>
            {
                reasons.push("unreadable");
                (i, j) = (i + 1, j + 1);
            }
            // Bit 5 as well: the firmware was not stopped.
            (Some((note::STOP_FAILURES, old)), Some((note::STOP_FAILURES, new)))
                if old ^ new == 0x20 && new & 0x20 != 0 && reasons.contains(&"compared") =>
            {
                reasons.push("compared");
                (i, j) = (i + 1, j + 1);
            }
            // Bit 1: the buffers were left alone, because the PMU still runs.
            (Some((note::STOP_FAILURES, old)), Some((note::STOP_FAILURES, new)))
                if (old ^ new) & !0x20 == 2 && new & 0x22 == 0x22 =>
            {
                if old & 0x20 == 0 {
                    reasons.push("compared");
                }
                reasons.push("buffers");
                (i, j) = (i + 1, j + 1);
            }
            _ => return Err(i),
        }
    }
    reasons.dedup();
    Ok(reasons)
}

fn explain_results(case: &Case, was: &Seen, now: &Seen) -> Option<&'static str> {
    let (old, new) = (was.results.as_str(), now.results.as_str());
    let lost = format!("{:?}", Error::Register(GPU_IS_LOST));
    let region =
        case.fail_read.is_some_and(|read| read.0 == 0x10_0cd4) || case.fail_write.is_some();
    let start = old.split(" (").next().unwrap();
    if case.fail_read.is_some() && old.replace("PmuFirmware", &lost) == new {
        Some("status")
    } else if case.name == "137190 = badf1100" {
        (new == "Err(Fault) (false, false) Ok(()) (false, false)").then_some("clock")
    } else if region
        && old == format!("{start} (false, false) Ok(()) (false, false)")
        && new == format!("{start} (true, false) Err(Protected) (true, false)")
    {
        Some("bounds")
    } else if new.contains("Unreadable")
        && (old.contains("Voltage") || case.name.starts_with("d610"))
    {
        Some("unreadable")
    } else if now.needs.0 {
        Some("again")
    } else if fecs_on(was, now) {
        let end = |text: &str, region| text.strip_suffix(region).map(String::from);
        let same = end(old, " (false, false)") == end(new, " (true, false)");
        same.then_some("fecs on")
    } else {
        None
    }
}

fn explain_second(was: &Seen, now: &Seen, results: Option<&'static str>) -> Option<&'static str> {
    let old_does_nothing = was.second.starts_with("Ok(())") && was.second.ends_with(", 0 writes");
    if !old_does_nothing {
        None
    } else if now.needs.1 {
        Some("again")
    } else if now.second.ends_with(", 0 writes") {
        // Only the marks differ, as they did before.
        results
    } else {
        None
    }
}

fn explain_reads(
    case: &Case,
    count: &BTreeMap<u32, i32>,
    was: &Seen,
    now: &Seen,
) -> Option<Vec<&'static str>> {
    if case.name == "22714 = 7" {
        return Some(vec!["engine"]);
    }
    if now.needs.0 {
        return Some(vec!["again"]);
    }
    if image_left_out(was, now) {
        return Some(vec!["free"]);
    }
    let mut reasons = Vec::new();
    for (register, extra) in count {
        let voltage = voltage::REGISTERS.iter().any(|known| known.0 == *register);
        reasons.push(match register {
            _ if case.name == "137190 = badf1100" => "clock",
            0x40_9800 if (1..=5).contains(extra) => "fecs",
            0 if (1..=3).contains(extra) => "gone",
            0x200 if *extra == 1 => "enables",
            _ if voltage && *extra > 0 && case.name.starts_with("fecs silent") => "waits",
            _ if voltage && *extra > 0 => "compared",
            _ if hub(*register) && not_stopped(now) => "buffers",
            0 | 0x200 | 0x10_a048 | 0x10_a040 | 0x10_a10c if *extra > 0 => "compared",
            _ => return None,
        });
    }
    reasons.sort();
    reasons.dedup();
    Some(reasons)
}

/// Differences of one case: one line for each kind, and whether it is a wanted one.
fn compare(case: &Case) -> (Vec<(bool, String)>, usize, usize) {
    let was = if case.mode == 1 {
        run_one(&self::case("good", |_| {}), true)
    } else {
        run_one(case, false)
    };
    let now = run_one(case, true);
    let writes = |seen: &Seen| -> Vec<(u32, u32)> {
        let trace = seen.trace.iter().filter(|access| access.0);
        trace.map(|access| (access.1, access.2)).collect()
    };
    let (a, b) = (writes(&was), writes(&now));
    let refused = case.name == "index does not read"
        && b.is_empty()
        && now.results == "Err(Fault) (true, false) Err(Protected) (true, false)";
    let mut lines = Vec::new();
    #[allow(clippy::type_complexity)]
    let mut line = |kind: &str, reasons: Option<Vec<&'static str>>, text: String| {
        let reasons = if refused {
            Some(vec!["index"])
        } else {
            reasons
        };
        let known = |reason: &&str| WANTED.iter().any(|wanted| wanted.0 == *reason);
        let wanted = case.mode != 1
            && reasons
                .as_ref()
                .is_some_and(|list| !list.is_empty() && list.iter().all(known));
        let why = if wanted {
            reasons.unwrap().join("+")
        } else {
            "NOT WANTED".into()
        };
        lines.push((wanted, format!("{kind} [{why}] {text}")));
    };
    if a != b {
        let why = if not_stopped(&now) {
            explain_late_buffers(case, &was, &now, &a, &b)
        } else {
            let plain = explain_writes(case, &was, &now, &a, &b);
            plain.or_else(|at| explain_late_buffers(case, &was, &now, &a, &b).map_err(|_| at))
        };
        let first = a.iter().zip(&b).position(|(a, b)| a != b);
        let at = why
            .as_ref()
            .err()
            .copied()
            .or(first)
            .unwrap_or(a.len().min(b.len()));
        let near = |list: &[(u32, u32)]| {
            let end = (at + 4).min(list.len());
            list[at.saturating_sub(2).min(end)..end].to_vec()
        };
        line(
            "WRITES",
            why.ok(),
            format!(
                "at {at} of {}/{}: {:x?} / {:x?}",
                a.len(),
                b.len(),
                near(&a),
                near(&b)
            ),
        );
    }
    if was.notes != now.notes {
        let why = explain_notes(case, &was, &now);
        let first = was.notes.iter().zip(&now.notes).position(|(a, b)| a != b);
        let at = why.as_ref().err().copied().or(first);
        let at = at.unwrap_or(was.notes.len().min(now.notes.len()));
        line(
            "NOTES",
            why.ok(),
            format!(
                "at {at}: {:x?} / {:x?}",
                was.notes.get(at),
                now.notes.get(at)
            ),
        );
    }
    let results = explain_results(case, &was, &now);
    if was.results != now.results {
        line(
            "RESULTS",
            results.map(|why| vec![why]),
            format!("{} / {}", was.results, now.results),
        );
    }
    if was.second != now.second {
        let why = explain_second(&was, &now, results).map(|why| vec![why]);
        line(
            "SECOND STOP",
            why,
            format!("{} / {}", was.second, now.second),
        );
    }
    if case.fail_read.is_none() && case.fail_write.is_none() {
        let mut count = BTreeMap::<u32, i32>::new();
        for (seen, step) in [(&was, -1), (&now, 1)] {
            for access in seen.trace.iter().filter(|access| !access.0) {
                *count.entry(access.1).or_default() += step;
            }
        }
        count.retain(|_, count| *count != 0);
        if !count.is_empty() {
            let mut text = format!("(new - old) {count:x?}");
            text.truncate(400);
            line("READS", explain_reads(case, &count, &was, &now), text);
        }
        // The order of all accesses without the registers whose number of reads differs. Where the
        // writes differ, that says it already.
        let plain = |seen: &Seen| -> Vec<(bool, u32, u32)> {
            let trace = seen.trace.iter().copied();
            trace.filter(|a| a.0 || !count.contains_key(&a.1)).collect()
        };
        let (c, d) = (plain(&was), plain(&now));
        if a == b && c != d {
            let at = c.iter().zip(&d).position(|(a, b)| a != b).unwrap_or(0);
            let near = |list: &[(bool, u32, u32)]| {
                list[at.saturating_sub(2)..(at + 4).min(list.len())].to_vec()
            };
            line(
                "ORDER",
                None,
                format!("at {at}: {:x?} / {:x?}", near(&c), near(&d)),
            );
        }
    }
    (lines, was.writes, was.reads)
}

fn case(name: &str, change: impl Fn(&mut Card) + Send + Sync + 'static) -> Case {
    Case {
        name: name.into(),
        change: Box::new(change),
        between: None,
        fail_write: None,
        fail_read: None,
        mode: 0,
        way: 0,
    }
}

/// `text` as an annotation of the job, and every panic from here on too.
pub(super) fn say(kind: &str, title: &str, text: &str) {
    use std::io::Write;
    static ONCE: std::sync::Once = std::sync::Once::new();
    let put = |kind: &str, title: &str, text: &str| {
        let text: String = text.chars().take(60_000).collect();
        let text = text.replace('%', "%25").replace('\n', "%0A");
        let title = title.replace([',', ':', '%'], ";");
        let line = format!("\n::{kind} title={title}::{text}\n");
        let _ = std::io::stderr().write_all(line.as_bytes());
    };
    ONCE.call_once(|| {
        std::panic::set_hook(Box::new(move |info| {
            let text: String = format!("{info}").chars().take(4000).collect();
            put("error", "panic", &text);
        }));
    });
    put(kind, title, text);
}

/// Every line to the log, how often each kind came, and an error for one that is not wanted.
fn finish(title: &str, report: Vec<(bool, String)>) {
    use std::io::Write;
    let mut kinds = BTreeMap::<String, usize>::new();
    for (_, line) in &report {
        let kind = line
            .split_once("]: ")
            .map_or(line.as_str(), |parts| parts.1);
        let kind = kind.split_once(']').map_or(kind, |parts| parts.0);
        *kinds.entry(format!("{kind}]")).or_default() += 1;
    }
    let mut text = format!("\nREPORT {title}\n");
    for (kind, count) in kinds {
        text += &format!("SUM {count} x {kind}\n");
    }
    let mut short = text.clone();
    for (_, line) in report.iter().filter(|line| !line.0) {
        short += &format!("OTHER {line}\n");
    }
    say("notice", title, &short);
    for (wanted, line) in &report {
        text += &format!("{} {line}\n", if *wanted { "wanted" } else { "OTHER" });
    }
    text += "END\n";
    std::io::stderr().write_all(text.as_bytes()).unwrap();
    let others = report.iter().filter(|line| !line.0).count();
    assert_eq!(
        others, 0,
        "differences that are not wanted, see the report {title}"
    );
}

fn run_all(cases: Vec<Case>) -> Vec<(bool, String)> {
    let mut report = Vec::new();
    let started = Instant::now();
    let next = AtomicUsize::new(0);
    std::thread::scope(|scope| {
        let handles: Vec<_> = (0..4)
            .map(|_| {
                scope.spawn(|| {
                    let mut report = Vec::new();
                    while started.elapsed() < Duration::from_secs(600) {
                        let Some(case) = cases.get(next.fetch_add(1, Ordering::Relaxed)) else {
                            break;
                        };
                        for (wanted, line) in compare(case).0 {
                            report.push((wanted, format!("[{}]: {line}", case.name)));
                        }
                    }
                    report
                })
            })
            .collect();
        for handle in handles {
            report.extend(handle.join().unwrap());
        }
    });
    let ran = next.load(Ordering::Relaxed);
    assert!(
        ran >= cases.len(),
        "only {ran} of {} cases in the time",
        cases.len()
    );
    report
}

fn named_cases() -> Vec<Case> {
    let mut cases = vec![case("good", |_| {})];
    for wrong in [
        Wrong::NotHandedOver,
        Wrong::Silent,
        Wrong::Garbage,
        Wrong::BadStatus,
        Wrong::NoReply(0),
        Wrong::NoReply(1),
        Wrong::NoReply(2),
        Wrong::Refuses(0),
        Wrong::Refuses(1),
        Wrong::Refuses(2),
        Wrong::Event(0),
        Wrong::Event(1),
        Wrong::Event(2),
        Wrong::Halts(0),
        Wrong::Halts(1),
        Wrong::Halts(2),
        Wrong::Voltage(0),
        Wrong::Voltage(700),
        Wrong::Voltage(1900),
        Wrong::VoltageAt(0),
        Wrong::VoltageAt(1),
        Wrong::VoltageAt(2),
        Wrong::VoltageWithFecs,
        Wrong::Arguments,
    ] {
        cases.push(case(&format!("{wrong:?}"), move |card| card.wrong = wrong));
        cases.push(case(&format!("hides {wrong:?}"), move |card| {
            card.wrong = wrong;
            card.pmu_hides = true;
        }));
    }
    cases.push(case("hides", |card| card.pmu_hides = true));
    cases.push(case("rebinds", |card| {
        card.forgotten = &[PMU + 0x480, PMU + 0xe00]
    }));
    cases.push(case("stays on", |card| card.pmu_stays_on = true));
    cases.push(case("load 0x10", |card| card.load_mailbox = 0x10));
    cases.push(case("load 7", |card| card.load_mailbox = 7));
    cases.push(case("load hangs", |card| card.load_hangs = true));
    cases.push(case("limit", |card| card.limit_error = 0x100));
    cases.push(case("fecs silent", |card| card.fecs_answers = false));
    cases.push(case("fecs silent, unload 9 9", |card| {
        card.fecs_answers = false;
        card.unload_mailboxes = vec![9, 9];
    }));
    cases.push(case("unload 9", |card| card.unload_mailboxes = vec![9]));
    cases.push(case("unload 9 7", |card| {
        card.unload_mailboxes = vec![9, 7]
    }));
    cases.push(case("unload 0x10", |card| {
        card.unload_mailboxes = vec![0x10]
    }));
    cases.push(case("unload nothing", |card| {
        card.unload_does_nothing = true
    }));
    for at in [
        0x3_fe00_0100,
        0x3_fe10_fffc,
        0x3_fe20_0000,
        0x3_fe21_0200,
        0x3_fe24_0000,
        0x3_fe26_0000,
    ] {
        cases.push(case(&format!("stuck {at:x}"), move |card| {
            card.stuck = Some(at)
        }));
    }
    for (register, value) in [
        (0x2284, 1),
        (0x2294, 0x0300_0002),
        (0x1704, 0x8001_0000),
        (0x2254, 0x1000_ff00),
        (0x2284, 0xbadf_1100),
        (0x2_2700 + 20, 7),
        (PMU + 0x108, 0),
        (PMU + 0x128, 0x20),
        (0x137_250, 0),
        (FECS + 0x100, 0),
        (GPCCS + 0x100, 0),
        (PMU + 0x100, 0x40),
        (0x10_0c80, 0xbadf_1100),
        (0xd610, 0xbadf_1100),
        (0x13_7190, 0xbadf_1100),
    ] {
        cases.push(case(&format!("{register:x} = {value:x}"), move |card| {
            card.set(register, value)
        }));
    }
    cases.push(case("index does not read", |card| {
        card.bad_reads = Some((0x10_0cd4, 0xbadf_1100, 2))
    }));
    for way in 1..4 {
        cases.push(Case {
            way,
            ..case(&format!("way {way}"), |_| {})
        });
        cases.push(Case {
            way,
            between: Some(Box::new(|card| {
                card.change_voltage();
                card.pmu_stays_on = true;
            })),
            ..case(&format!("way {way}, voltage, PMU stays on"), |_| {})
        });
        cases.push(Case {
            way,
            between: Some(Box::new(|card| card.change_voltage())),
            ..case(&format!("way {way}, voltage"), |_| {})
        });
        cases.push(Case {
            way,
            between: Some(Box::new(|card| card.pmu_stays_on = true)),
            ..case(&format!("way {way}, PMU stays on"), |_| {})
        });
    }
    cases
}

#[test]
fn trace_named_cases() {
    let cases = named_cases();
    let count = cases.len();
    let report = run_all(cases);
    let (_, writes, reads) = compare(&case("good", |_| {}));
    let title = format!("{count} cases, good case {writes} writes {reads} reads outside PRAMIN");
    finish(&title, report);
}

#[test]
fn trace_every_failing_write() {
    let (_, writes, _) = compare(&case("good", |_| {}));
    let cases = (1..=writes)
        .map(|at| Case {
            fail_write: Some(at),
            ..case(&format!("write {at}"), |_| {})
        })
        .collect();
    finish(&format!("{writes} failing writes"), run_all(cases));
}

/// The reads of a good start and stop outside PRAMIN, each with its number.
fn failing_reads() -> (Vec<(u32, usize)>, usize) {
    let good = run_one(&case("good", |_| {}), false);
    let mut seen = BTreeMap::<u32, usize>::new();
    let mut list = Vec::new();
    for (_, register, _) in good.trace.iter().filter(|a| !a.0 && !pramin(a.1)) {
        let nth = seen.entry(*register).or_default();
        *nth += 1;
        list.push((*register, *nth));
    }
    let reads = list.len();
    (list, reads)
}

#[test]
fn trace_failing_reads() {
    let (list, reads) = failing_reads();
    // The voltage loop repeats itself; take each of the first and last ones.
    let wanted = |at: &usize| *at < 400 || *at > reads - 900 || at.is_multiple_of(37);
    let voltage = |at: &usize| {
        let mut registers = voltage::REGISTERS.iter();
        registers.any(|register| register.0 == list[*at].0)
    };
    let make = |at: usize, mode: u32| Case {
        fail_read: Some(list[at]),
        mode,
        ..case(&format!("read {at} {:x?}", list[at]), |_| {})
    };
    let mut others: Vec<Case> = Vec::new();
    let (mut once, mut twice) = (Vec::new(), Vec::new());
    for at in (0..reads).filter(wanted) {
        if !voltage(&at) {
            others.push(make(at, 0));
        } else if once.len() < 330 && (at < 400 || at > reads - 300 || at.is_multiple_of(7)) {
            once.push(make(at, 1));
            twice.push(make(at, 2));
        }
    }
    let title = format!("{} voltage reads that fail once", once.len());
    finish(&title, run_all(once));
    let title = format!("{} voltage reads that fail twice", twice.len());
    finish(&title, run_all(twice));
    let title = format!("{} of {reads} failing reads", others.len());
    finish(&title, run_all(others));
}

/// The library at an earlier commit, on the same card and with the same calls: every access, also
/// to video memory and to the copies of the MMU's registers, then the notes and the results.
macro_rules! earlier {
    ($name:ident, $module:ident) => {
        fn $name(case: &Case) -> Whole {
            use super::$module as lib;
            let mut host = Traced::of(case, 1);
            let mut transport = Transport::default();
            let results = with_images(|layout, images| {
                let init = |host: &mut Traced| Ok(host.write32(0x40_0500, 0x1_0001)?);
                let place = lib::memory::Layout::new(VRAM, &[]).unwrap();
                assert_eq!(place.wpr(), layout.wpr());
                let unload = lib::memory::AcrImage {
                    bytes: images.unload.bytes,
                    firmware: images.unload.firmware,
                };
                let load = lib::memory::AcrImage {
                    bytes: images.load.bytes,
                    firmware: images.load.firmware,
                };
                let files = lib::memory::Images {
                    region: images.region,
                    tables: images.tables,
                    load,
                    unload,
                };
                let firmware = lib::firmware::PmuFirmware {
                    boot_vector: BOOT_VECTOR,
                    transport: &mut transport,
                };
                let mut session = lib::Session::default();
                let (host, session) = (&mut host, &mut session);
                let a = lib::start(host, session, place, &files, firmware, init);
                if let Some(between) = &case.between {
                    between(&mut host.card);
                }
                let b = match case.way {
                    0 => lib::stop(host, session, Some(unload)),
                    1 => lib::stop(host, session, None),
                    2 => lib::stop_after_failure(host, session, Some(unload)),
                    _ => lib::check_in_use(host, session).and(lib::stop(
                        host,
                        session,
                        Some(unload),
                    )),
                };
                let c = lib::stop(host, session, Some(unload));
                let marks = [
                    session.needs_stop(),
                    session.still_protected(),
                    session.pmu_runs(),
                    session.distrusted(),
                    session.voltage_changed(),
                    session.unreadable(),
                ];
                format!("{a:?} {b:?} {c:?} {marks:?}")
            });
            (host.whole.unwrap(), host.card.notes, results)
        }
    };
}

type Whole = (Vec<(bool, u32, u32)>, Vec<(u32, u32)>, String);
earlier!(now, gp100_secure_boot);
earlier!(at_5b45513a7, gp100_prev);
earlier!(at_20a22652c, gp100_last);
earlier!(at_b4365472a, gp100_third);

/// A good start and stop make the same accesses in the same order as at 5b45513a7, the reads and
/// the notes too, with each way to stop.
#[test]
fn good_case_is_that_of_5b45513a7() {
    let mut failed = false;
    let mut report = String::new();
    // Way 1 has no unload image at first, so its second stop is one after a stop that failed.
    for way in [0, 2, 3] {
        let case = Case {
            way,
            ..case(&format!("way {way}"), |_| {})
        };
        let (a, b) = (at_5b45513a7(&case), now(&case));
        let part = a.0.iter().zip(&b.0).position(|(a, b)| a != b);
        let around = |of: &Whole| {
            let at = part.unwrap_or(0);
            format!("{:x?}", &of.0[at.saturating_sub(4)..(at + 12).min(of.0.len())])
        };
        if a != b {
            let text = format!(
                "parts at {part:?} of {} and {}\n{}\n{}\nnotes {}, {} {}",
                a.0.len(),
                b.0.len(),
                around(&a),
                around(&b),
                a.1 == b.1,
                a.2,
                b.2
            );
            say("error", &format!("way {way}"), &text);
            failed = true;
            continue;
        }
        let writes = b.0.iter().filter(|access| access.0).count();
        let all = b.0.len();
        let notes = b.1.len();
        report += &format!(
            "SAME way {way}: {all} accesses, {writes} of them writes, {notes} notes, {}\n",
            b.2
        );
    }
    say("notice", "good cases against 5b45513a7", &report);
    assert!(!failed);
}

/// Which cases differ from 20a22652c at all, and whether the reset of GR failed in them.
#[test]
fn only_a_failed_reset_of_gr_differs_from_20a22652c() {
    let mut cases = named_cases();
    let (_, writes, _) = compare(&case("good", |_| {}));
    cases.extend((1..=writes).map(|at| Case {
        fail_write: Some(at),
        ..case(&format!("write {at}"), |_| {})
    }));
    let (list, reads) = failing_reads();
    let wanted = |at: &usize| *at < 400 || *at > reads - 900 || at.is_multiple_of(37);
    cases.extend((0..reads).filter(wanted).map(|at| Case {
        fail_read: Some(list[at]),
        ..case(&format!("read {at} {:x?}", list[at]), |_| {})
    }));
    let count = cases.len();
    let next = AtomicUsize::new(0);
    let lines = std::thread::scope(|scope| {
        let work = || {
            let mut lines = Vec::new();
            while let Some(case) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                let (a, b) = (at_20a22652c(case), now(case));
                if a != b {
                    let bits = |seen: &Whole| -> Vec<u32> {
                        let notes = seen.1.iter();
                        let notes = notes.filter(|note| note.0 == note::STOP_FAILURES);
                        notes.map(|note| note.1).collect()
                    };
                    let bits = (bits(&a), bits(&b));
                    let known = bits.1.iter().any(|bits| bits & 3 == 3);
                    let ends = b.2.ends_with("Ok(()) [false, false, false, false, false, false]");
                    lines.push((
                        known && ends && a.2 == b.2,
                        format!("DIFFERS [{}]: {:x?}, {}", case.name, bits, b.2),
                    ));
                }
            }
            lines
        };
        let handles: Vec<_> = (0..4).map(|_| scope.spawn(work)).collect();
        let lines = handles.into_iter().flat_map(|handle| handle.join().unwrap());
        lines.collect::<Vec<_>>()
    });
    let mut text = format!("\nREPORT {count} cases against 20a22652c\n");
    for (known, line) in &lines {
        text += &format!("{} {line}\n", if *known { "wanted" } else { "OTHER" });
    }
    say("notice", "differences from 20a22652c", &text);
    assert!(lines.iter().all(|line| line.0));
}

/// The named cases, each failing write and failing reads as above: no access, note or result
/// differs from b4365472a. Only a cycle of GR that does not read back ends the start now.
#[test]
fn only_a_failed_cycle_of_gr_differs_from_b4365472a() {
    let mut cases = named_cases();
    let (_, writes, _) = compare(&case("good", |_| {}));
    cases.extend((1..=writes).map(|at| Case {
        fail_write: Some(at),
        ..case(&format!("write {at}"), |_| {})
    }));
    let (list, reads) = failing_reads();
    let wanted = |at: &usize| *at < 400 || *at > reads - 900 || at.is_multiple_of(37);
    cases.extend((0..reads).filter(wanted).map(|at| Case {
        fail_read: Some(list[at]),
        ..case(&format!("read {at} {:x?}", list[at]), |_| {})
    }));
    const PMC: u32 = 0x4c00_312d;
    let off = PMC & !0x1100;
    let (enables, once) = (0x200, 1);
    let cycles = [
        Case {
            between: Some(Box::new(|card| card.graphics_stays_on = false)),
            ..case("cycle: GR stays on", |card| card.graphics_stays_on = true)
        },
        case("cycle: a fault word at off", move |card| {
            card.bad_after = Some(((enables, off), (enables, 0xbad0_0200, once)))
        }),
        case("cycle: a fault word at on", move |card| {
            card.set(enables, off);
            card.bad_after = Some(((enables, PMC), (enables, 0xbadf_1100, once)))
        }),
        case("cycle: GR stays off", move |card| {
            card.set(enables, off);
            card.bad_after = Some(((enables, PMC), (enables, off, once)))
        }),
    ];
    let count = cases.len();
    cases.extend(cycles);
    let next = AtomicUsize::new(0);
    let lines = std::thread::scope(|scope| {
        let work = || {
            let mut lines = Vec::new();
            while let Some(case) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                let (a, b) = (at_b4365472a(case), now(case));
                let cycle = case.name.starts_with("cycle");
                if a == b && !cycle {
                    continue;
                }
                let part = a.0.iter().zip(&b.0).position(|(a, b)| a != b);
                let (stage, hub) = (
                    b.1.iter().find(|note| note.0 == note::FAILED_STAGE),
                    |seen: &Whole| seen.0.iter().any(|access| access.0 && hub(access.1)),
                );
                let fits = cycle
                    && a != b
                    && b.2.starts_with("Err(Fault)")
                    && b.2.ends_with("Ok(()) [false, false, false, false, false, false]")
                    && stage == Some(&(note::FAILED_STAGE, Stage::Reset as u32))
                    && !hub(&b);
                lines.push((
                    fits,
                    format!(
                        "DIFFERS [{}]: from access {part:?} of {} / {}, MMU buffers written {} / {}, {} / {}",
                        case.name, a.0.len(), b.0.len(), hub(&a), hub(&b), a.2, b.2
                    ),
                ));
            }
            lines
        };
        let handles: Vec<_> = (0..4).map(|_| scope.spawn(work)).collect();
        let lines = handles.into_iter().flat_map(|handle| handle.join().unwrap());
        lines.collect::<Vec<_>>()
    });
    let mut text = format!("\nREPORT {count} cases against b4365472a, and 4 of the cycle\n");
    for (known, line) in &lines {
        text += &format!("{} {line}\n", if *known { "wanted" } else { "OTHER" });
    }
    say("notice", "differences from b4365472a", &text);
    assert!(lines.len() == 4 && lines.iter().all(|line| line.0));
}
