// TEMPORARY: every register that a teardown or the error path of a start writes, and what may run
// when it does. The rows go to the log of the job.
extern crate std;
use super::{
    card::{with_images, Card, Wrong, BOOT_VECTOR, PMC, PMU, VRAM},
    *,
};
use crate::gpu::{pmu_fbq::Transport, stage::GPU_IS_LOST};
use std::{collections::BTreeMap, format, string::String, vec, vec::Vec};

type Rows = BTreeMap<(&'static str, u32), BTreeMap<String, usize>>;

/// The card, with what may run on it, and a row for each write of a phase that has a name.
struct Watched {
    card: Card,
    phase: &'static str,
    fecs: bool,
    firmware: bool,
    fail: Option<(bool, usize)>,
    accesses: [usize; 2],
    rows: Rows,
}

impl Watched {
    fn new(card: Card) -> Self {
        Self {
            card,
            phase: "",
            fecs: false,
            firmware: false,
            fail: None,
            accesses: [0; 2],
            rows: Rows::new(),
        }
    }
    fn fails(&mut self, write: bool) -> bool {
        let count = &mut self.accesses[usize::from(write)];
        *count += 1;
        let fails = self.fail == Some((write, *count));
        if fails && self.phase.is_empty() {
            self.phase = "1 failed step";
        }
        fails
    }
}

fn pramin(register: u32) -> bool {
    (0x70_0000..0x80_0000).contains(&register)
}

impl RegisterIo for Watched {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        if !pramin(register) && self.fails(false) {
            return Err(GPU_IS_LOST);
        }
        self.card.read32(register)
    }
    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if !self.phase.is_empty() {
            let graphics = self.card.get(PMC_ENABLE) & 1 << 12 != 0;
            let pmu = match (self.card.pmu_live, self.firmware) {
                (false, _) => "off",
                (true, true) => "FIRMWARE",
                _ if self.card.get(PMU + 0x100) & 0x10 != 0 => "image halted",
                _ => "IMAGE RUNS",
            };
            let fecs = if self.fecs { ", FECS RUNS" } else { "" };
            let on = if graphics { "on" } else { "off" };
            let state = format!("GR {on}{fecs}, PMU {pmu}");
            let register = if pramin(register) { 0x70_0000 } else { register };
            let row = self.rows.entry((self.phase, register)).or_default();
            *row.entry(state).or_default() += 1;
        }
        if !pramin(register) && self.fails(true) {
            return Err(GPU_IS_LOST);
        }
        let result = self.card.write32(register, value);
        match (register, value) {
            (0x10_a100, 2) => self.firmware = false,
            (0x10_a130, 2) => self.firmware = true,
            (0x40_9130, 2) => self.fecs = true,
            (PMC_ENABLE, _) => self.fecs &= self.card.get(PMC_ENABLE) & 1 << 12 != 0,
            _ => {}
        }
        result
    }
}

impl Host for Watched {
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
        match code {
            note::FAILED_STAGE => self.phase = "2 readouts of the step",
            0x4c47_032d if self.phase.starts_with('2') => self.phase = "3 stop",
            _ => {}
        }
        self.card.note(code, value)
    }
}

fn add(rows: &mut Rows, more: Rows) {
    for (key, states) in more {
        let row = rows.entry(key).or_default();
        for (state, count) in states {
            *row.entry(state).or_default() += count;
        }
    }
}

fn print(title: &str, rows: &Rows) {
    let mut table = BTreeMap::<(&str, String), Vec<String>>::new();
    for ((phase, register), states) in rows {
        for (state, count) in states {
            let list = table.entry((phase, state.clone())).or_default();
            list.push(format!("{register:06x} x{count}"));
        }
    }
    let mut text = format!("REPORT {title}\n");
    for ((phase, state), list) in table {
        text += &format!("{phase} | {state} | {}\n", list.join(" "));
    }
    super::super::p100_trace::say("notice", title, &text);
}

/// The combinations of the test of the rules, after a start that ran on this card.
#[test]
fn rows_of_the_rules() {
    const BAD: u32 = 0xbadf_1100;
    const FOREVER: usize = usize::MAX;
    let images: [fn(&mut Card); 5] = [
        |_| {},
        |card| card.unload_hangs = true,
        |card| card.unload_does_nothing = true,
        |card| card.unload_mailboxes = vec![0x10; 4],
        |card| card.unload_mailboxes = vec![7; 4],
    ];
    let reads = [
        None,
        Some((PMC_ENABLE, BAD, 2)),
        Some((PMC_ENABLE, BAD, FOREVER)),
        Some((WPR_INFO, BAD, FOREVER)),
        Some((0x10_0ccc, BAD, FOREVER)),
        Some((voltage::REGISTERS[3].0, BAD, FOREVER)),
    ];
    let mut rows = Rows::new();
    for (load_hangs, wrong) in [
        (false, Wrong::Nothing),
        (true, Wrong::Nothing),
        (false, Wrong::Silent),
    ] {
        let mut card = Card::with(wrong);
        card.load_hangs = load_hangs;
        let mut host = Watched::new(card);
        let mut state = Session {
            regions: regions(&mut host).unwrap(),
            pmc_enable: PMC,
            ..Session::default()
        };
        with_images(|layout, files| {
            let firmware = PmuFirmware {
                boot_vector: BOOT_VECTOR,
                transport: &mut Transport::default(),
            };
            let init = |_: &mut Watched| Ok(());
            let _ = run(&mut host, &mut state, layout, files, firmware, init);
            host.card.stores.clear();
            for resets in 0..16u32 {
                for graphics in [false, true] {
                    for image in images {
                        for read in reads {
                            for used in [false, true] {
                                let mut host = Watched {
                                    card: host.card.clone(),
                                    phase: "4 check_in_use",
                                    fecs: host.fecs,
                                    firmware: host.firmware,
                                    fail: None,
                                    accesses: [0; 2],
                                    rows: Rows::new(),
                                };
                                let mut session = Session { ..state };
                                host.card.bad_resets =
                                    if resets > 7 { resets | !7 } else { resets };
                                host.card.graphics_stays_on = graphics;
                                host.card.bad_reads = read;
                                image(&mut host.card);
                                if used {
                                    let _ = check_in_use(&mut host, &mut session);
                                }
                                host.phase = "5 stop, called";
                                for _ in 0..2 {
                                    let _ = stop(&mut host, &mut session, Some(files.unload));
                                }
                                add(&mut rows, host.rows);
                            }
                        }
                    }
                }
            }
        });
    }
    print("the teardown under the faults of the rules", &rows);
}

/// Every single register access of a good start fails once, and that of the start's own `stop`
/// follows.
#[test]
fn rows_of_a_failed_step() {
    let one = |fail: Option<(bool, usize)>| {
        let mut host = Watched::new(Card::new());
        host.fail = fail;
        let mut session = Session::default();
        with_images(|layout, files| {
            let firmware = PmuFirmware {
                boot_vector: BOOT_VECTOR,
                transport: &mut Transport::default(),
            };
            let init = |_: &mut Watched| Ok(());
            let result = start(&mut host, &mut session, layout, files, firmware, init);
            (result, host.accesses, host.rows)
        })
    };
    let (result, [reads, writes], _) = one(None);
    assert!(result.is_ok());
    let reads: Vec<_> = (1..=reads)
        .filter(|at| *at < 500 || *at > reads - 900 || at.is_multiple_of(37))
        .map(|at| (false, at))
        .collect();
    let mut rows = Rows::new();
    let mut failed = 0;
    for fail in (1..=writes).map(|at| (true, at)).chain(reads) {
        let (result, _, more) = one(Some(fail));
        // A read that is tried again, or one that only the notes need.
        if result.is_err() {
            failed += 1;
            add(&mut rows, more);
        }
    }
    print(&format!("{failed} failed starts"), &rows);
}

/// The starts that fail because of what the firmware or the ACR does.
#[test]
fn rows_of_wrong_firmware() {
    let mut rows = Rows::new();
    let mut run = |change: &dyn Fn(&mut Card)| {
        let mut card = Card::new();
        change(&mut card);
        let mut host = Watched::new(card);
        let mut session = Session::default();
        with_images(|layout, files| {
            assert!(layout == Layout::new(VRAM, &[]).unwrap());
            let firmware = PmuFirmware {
                boot_vector: BOOT_VECTOR,
                transport: &mut Transport::default(),
            };
            let init = |_: &mut Watched| Ok(());
            let _ = start(&mut host, &mut session, layout, files, firmware, init);
        });
        add(&mut rows, host.rows);
    };
    for wrong in [
        Wrong::NotHandedOver,
        Wrong::Silent,
        Wrong::Garbage,
        Wrong::BadStatus,
        Wrong::NoReply(0),
        Wrong::NoReply(1),
        Wrong::NoReply(2),
        Wrong::Refuses(1),
        Wrong::Event(1),
        Wrong::Halts(1),
        Wrong::Voltage(0),
        Wrong::Voltage(700),
        Wrong::VoltageAt(1),
        Wrong::VoltageWithFecs,
        Wrong::Arguments,
    ] {
        for resets in [0, 1, 2, 4, u32::MAX << 3] {
            run(&|card| {
                card.wrong = wrong;
                // The three resets of a good start come first.
                card.bad_resets = resets << 3;
            });
        }
    }
    run(&|card| card.load_hangs = true);
    run(&|card| card.load_mailbox = 0x10);
    run(&|card| card.load_mailbox = 7);
    run(&|card| card.limit_error = 0x100);
    run(&|card| card.fecs_answers = false);
    print("wrong firmware", &rows);
}
