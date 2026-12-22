extern crate std;
use super::super::gp100_acr::tests::{bootloader, early_release};
use super::*;
use crate::{le, mmu::vram::legacy_vram_window};
use std::{collections::BTreeMap, vec, vec::Vec};

const VRAM: u64 = 16 << 30;
const PMC: u32 = 0x4c00_312d;
/// The bits of `NV_PMC_ENABLE` that keep a one. All ones would read as a dead card.
const PMC_BITS: u32 = 0x7fff_ffff;
const MMU: [(u32, u32); 4] = [
    (FB_MMU_CTRL, 0x0100_8063),
    (FB_MMU_BUFFER_SIZE, 0x0002_0011),
    (FB_MMU_WRITE, 0x0123_4500),
    (FB_MMU_READ, 0x0123_6500),
];

/// A P100 as far as this sequence reaches: video memory behind the PRAMIN window, the indexed
/// region register, a PMU that runs whatever its bound page tables map at `CODE_VA`, FECS.
struct Card {
    regs: BTreeMap<u32, u32>,
    writes: Vec<(u32, u32)>,
    notes: Vec<(u32, u32)>,
    memory: BTreeMap<u64, u32>,
    /// Raw words of region 1 and 2 start and limit, `address >> 8`.
    regions: [u32; 4],
    data_port: usize,
    data: [u32; 32],
    clock: u64,
    load_mailbox: u32,
    /// What the unload answers, one entry for each run and 0 after them.
    unload_mailboxes: Vec<u32>,
    /// The unload answers 0 and releases nothing.
    unload_does_nothing: bool,
    /// The load protects the region and then never halts.
    load_hangs: bool,
    /// The PMU was started and not reset since.
    pmu_live: bool,
    /// A write to the ACR's code page came while `pmu_live`.
    code_pulled_away: bool,
    /// Added to the limit the load sets.
    limit_error: u32,
    fecs_answers: bool,
    /// A video memory word that does not keep writes.
    stuck: Option<u64>,
}

impl Card {
    fn new() -> Self {
        let mut regs = BTreeMap::from([
            (0, 0x1300_00a1),
            (PMC_ENABLE, PMC),
            (PRAMIN_WINDOW, 0x0003_fff0),
            (PMU + 0x108, 0x40),
            // A copy engine with reset bit 6 on runlist 2, then graphics with bit 12 on runlist 0.
            (PTOP_DEVICE_INFO, 0x8000_0001),
            (
                PTOP_DEVICE_INFO + 4,
                0x8000_0002 | 2 << 21 | 0x10 | 6 << 9 | 4,
            ),
            (PTOP_DEVICE_INFO + 8, 3 | 1 << 2),
            (PTOP_DEVICE_INFO + 16, 0x8000_0002 | 0x10 | 12 << 9 | 4),
            (PTOP_DEVICE_INFO + 20, 3),
            (FECS + CPUCTL, 0x40),
            (GPCCS + CPUCTL, 0x40),
        ]);
        regs.extend(MMU);
        Self {
            regs,
            writes: Vec::new(),
            notes: Vec::new(),
            memory: BTreeMap::new(),
            // As a released region reads: the limit below the start.
            regions: [0x0fff_ff00, 0, 0, 0],
            data_port: 0,
            data: [0; 32],
            clock: 0,
            load_mailbox: 0,
            unload_mailboxes: Vec::new(),
            unload_does_nothing: false,
            load_hangs: false,
            pmu_live: false,
            code_pulled_away: false,
            limit_error: 0,
            fecs_answers: true,
            stuck: None,
        }
    }

    fn set(&mut self, register: u32, value: u32) {
        self.regs.insert(register, value);
    }

    fn get(&self, register: u32) -> u32 {
        self.regs.get(&register).copied().unwrap_or(0)
    }

    fn window(&self, register: u32) -> u64 {
        (u64::from(self.get(PRAMIN_WINDOW)) << 16) + u64::from(register - PRAMIN)
    }

    fn word(&self, address: u64) -> u32 {
        self.memory.get(&address).copied().unwrap_or(0xdead_dead)
    }

    fn entry(&self, address: u64) -> u64 {
        u64::from(self.word(address)) | u64::from(self.word(address + 4)) << 32
    }

    /// Walks the page tables of the bound instance block, as the PMU's memory interface does.
    fn translate(&self, va: u64) -> u64 {
        let instance = u64::from(self.get(PMU + 0x480) & 0x0fff_ffff) << 12;
        let directory = |entry: u64| {
            assert_eq!(entry & 0xf, 2, "a video memory directory");
            (entry >> 8) << 12
        };
        let mut table = self.entry(instance + 0x200) & !0xfff;
        for shift in [47, 38, 29] {
            table = directory(self.entry(table + (va >> shift & 0x1ff) * 8));
        }
        table = directory(self.entry(table + (va >> 21 & 0xff) * 16 + 8));
        let entry = self.entry(table + (va >> 12 & 0x1ff) * 8);
        assert_eq!(entry & 0xff, 1, "a valid video memory page");
        ((entry >> 8) << 12) + (va & 0xfff)
    }

    /// The staged bootloader and its descriptor name an image; whether it is the load or the unload
    /// image shows in the region descriptor.
    fn run_pmu(&mut self) {
        assert_eq!(self.get(PMU + 0x104), 0xfd00);
        assert_eq!((self.data[8], self.data[9]), (1, CODE_VA as u32));
        let descriptor = self.translate(u64::from(self.data[16]));
        self.pmu_live = true;
        let load = self.word(descriptor + 0x20c) == 2;
        let mailbox = if load {
            if self.load_mailbox == 0 {
                let end = self.word(descriptor + 0x214);
                self.regions[0] = self.word(descriptor + 0x210);
                self.regions[1] = end - 0x200 + self.limit_error;
            }
            self.load_mailbox
        } else {
            let mailbox = match self.unload_mailboxes.is_empty() {
                true => 0,
                false => self.unload_mailboxes.remove(0),
            };
            if mailbox == 0 && !self.unload_does_nothing {
                self.regions = [0x0fff_ff00, 0, 0, 0];
            }
            mailbox
        };
        self.regs.insert(PMU + MAILBOX0, mailbox);
        let halted = !(load && self.load_hangs);
        self.regs
            .insert(PMU + CPUCTL, if halted { 0x10 } else { 0 });
    }

    fn protected(&self) -> bool {
        self.regions[1] >= self.regions[0]
    }

    fn note_values(&self, code: u32) -> Vec<u32> {
        let notes = self.notes.iter().filter(|note| note.0 == code);
        notes.map(|note| note.1).collect()
    }

    fn position(&self, write: (u32, u32)) -> usize {
        self.writes.iter().position(|&seen| seen == write).unwrap()
    }

    fn assert_restored(&self) {
        assert!(!self.protected());
        assert!(!self.code_pulled_away);
        assert_eq!(self.get(PMC_ENABLE), PMC);
        assert_eq!(self.get(PRAMIN_WINDOW), 0x0003_fff0);
        for (register, value) in MMU {
            assert_eq!(self.get(register), value, "{register:#x}");
        }
    }
}

impl RegisterIo for Card {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        Ok(match register {
            WPR_INFO => {
                let index = self.get(WPR_INFO) & 0xf;
                let bound = self.regions.get(index.wrapping_sub(2) as usize);
                bound.copied().unwrap_or(0) & 0xffff_ff00 | index
            }
            0x70_0000..0x80_0000 => self.word(self.window(register)),
            0x10_a1c4 => {
                self.data_port += 1;
                self.data[self.data_port - 1]
            }
            _ => self.get(register),
        })
    }

    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if (0x70_0000..0x80_0000).contains(&register) {
            let address = self.window(register);
            let code = Layout::new(VRAM).unwrap().code();
            if (code..code + CODE_BYTES as u64).contains(&address) {
                self.code_pulled_away |= self.pmu_live;
            }
            if self.stuck != Some(address) {
                self.memory.insert(address, value);
            }
            return Ok(());
        }
        self.writes.push((register, value));
        self.regs.insert(register, value);
        match register {
            PMC_ENABLE if value & !PMC_BITS != 0 => {
                self.regs.insert(PMC_ENABLE, value & PMC_BITS);
            }
            PMC_ENABLE if value & PMC_ENABLE_PMU == 0 => {
                self.regs.insert(PMU + 0x20c, 0);
                self.regs.insert(PMU + CPUCTL, 0);
                self.pmu_live = false;
            }
            // The bind trigger, then its acknowledge.
            0x10_a480 => self.set(PMU + 0x20c, 5 << 12),
            0x10_a058 => self.set(PMU + 0x20c, 0),
            0x10_a1c0 => self.data_port = 0,
            0x10_a1c4 => {
                self.data[self.data_port] = value;
                self.data_port += 1;
            }
            0x10_a100 if value == 2 => self.run_pmu(),
            0x40_9130 if self.fecs_answers => self.set(FECS_MAILBOX0, 1),
            FECS_METHOD_PUSH => {
                let size = match value {
                    0x10 => 0x15_c600,
                    0x16 => 0xf_0c00,
                    0x25 => 0x5400,
                    _ => 0,
                };
                self.regs.insert(FECS_MAILBOX0, size);
            }
            _ => {}
        }
        Ok(())
    }
}

impl Host for Card {
    fn delay_us(&mut self, microseconds: u32) {
        self.clock += u64::from(microseconds) * 1000;
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.clock
    }
    fn tick(&mut self) {
        self.clock += 4_000_000;
    }
    fn note(&mut self, code: u32, value: u32) {
        self.notes.push((code, value));
    }
}

/// Runs `start` with images made from the ACR tests' files, then `then`.
fn with_images(
    card: &mut Card,
    init: impl FnOnce(&mut Card) -> Result<(), Error>,
    then: impl FnOnce(&mut Card, &mut Session, Unload<'_>, Result<ContextSizes, Error>),
) {
    let (ucode, boot) = (early_release(), bootloader());
    let firmware = AcrFirmware::parse(&ucode, &boot).unwrap();
    let layout = Layout::new(VRAM).unwrap();
    let mut load = vec![0; firmware.image_size()];
    firmware.load_image(layout.wpr(), false, &mut load).unwrap();
    let mut image = vec![0; firmware.image_size()];
    firmware.unload_image(false, &mut image).unwrap();
    let mut tables = vec![0xee; TABLE_BYTES];
    layout.page_tables(&mut tables).unwrap();
    let region: Vec<u8> = (0..REGION_BYTES).map(|at| (at >> 8) as u8).collect();
    let unload = Unload {
        image: &image,
        firmware: &firmware,
    };
    let images = Images {
        region: &region,
        tables: &tables,
        load: &load,
        load_firmware: &firmware,
        unload,
    };
    let mut session = Session::default();
    let result = start(card, &mut session, layout, &images, init);
    then(card, &mut session, unload, result);
}

#[test]
fn only_the_pcie_16_gb_board_is_tested() {
    assert!(board_tested(0x15f8));
    // P100 PCIe 12 GB, P100 SXM2, Quadro GP100.
    for device in [0x15f7, 0x15f9, 0x15f0] {
        assert!(!board_tested(device), "{device:#x}");
    }
}

#[test]
fn the_layout_stays_in_the_guard_above_the_allocator() {
    for vram in [512 << 20, (512 << 20) + 0x1_1000, 12 << 30, VRAM] {
        let layout = Layout::new(vram).unwrap();
        assert!(layout.wpr() >= legacy_vram_window(vram).0, "{vram:#x}");
        assert!(layout.mmu_read() + MMU_BUFFER_BYTES <= vram);
        assert_eq!(layout.wpr() % 0x4_0000, 0);
    }
    assert_eq!(Layout::new(VRAM).unwrap().wpr(), 0x3_fe00_0000);
    assert_eq!(Layout::new((512 << 20) - 1), None);
    assert_eq!(Layout::new(0), None);
}

#[test]
fn start_boots_both_falcons_and_stop_takes_it_back() {
    let mut card = Card::new();
    let init = |card: &mut Card| Ok(card.write32(0x40_0500, 0x1_0001)?);
    with_images(&mut card, init, |card, session, unload, result| {
        let sizes = ContextSizes {
            main: 0x15_c600,
            zcull: 0xf_0c00,
            pm: 0x5400,
        };
        assert_eq!(result, Ok(sizes));
        assert!(card.protected());
        assert_eq!(card.regions[..2], [0x3fe_0000, 0x3fe_0200]);
        assert_eq!(card.get(PMC_ENABLE), PMC_BITS);
        assert_eq!(card.get(PRAMIN_WINDOW), 0x0003_fff0);
        assert_eq!(card.get(FB_MMU_CTRL), 0x0100_9863);
        assert_eq!(card.get(FB_MMU_BUFFER_SIZE), 0x0004_0011);
        assert_eq!(card.get(FB_MMU_WRITE), 0x03fe_0600);
        assert_eq!(card.get(FB_MMU_READ), 0x03fe_0800);

        // GR leaves reset before its setup, the ACR follows the setup, and GPCCS starts first.
        let order = [
            (PMC_ENABLE, PMC & !0x1100),
            (PMC_ENABLE, u32::MAX),
            (FB_MMU_READ, 0x03fe_0800),
            (0x40_0500, 0x1_0001),
            (PMU + CPUCTL, 2),
            (GPCCS + 0x130, 2),
            (FECS + 0x130, 2),
            (FECS_METHOD_PUSH, 0x21),
            (FECS_METHOD_PUSH, 0x10),
        ]
        .map(|write| card.position(write));
        assert!(order.is_sorted(), "{order:?}");
        assert_eq!(card.note_values(note::STAGE), [11, 0, 1, 2, 3, 5, 8, 9, 10]);
        assert_eq!(card.note_values(note::LOAD_STAGE), [1, 2, 3, 4, 5]);
        assert_eq!(card.note_values(note::CONTEXT_SIZES), [0x15_c600]);
        assert_eq!(card.note_values(note::FAILED_STAGE), []);

        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
        // GR and PFIFO are off before the unload image runs, and stay off until it is done.
        assert_eq!(card.writes[0], (PMC_ENABLE, PMC_BITS & !0x1100));
        let last = card.writes.last();
        assert_eq!(last, Some(&(PMC_ENABLE, PMC)));
        assert_eq!(card.note_values(note::UNLOAD_RESULT), [0]);
        assert_eq!(card.note_values(note::STOP_FAILURES), [0]);
        assert_eq!(card.note_values(note::WPR_BEFORE_AFTER + 2), [0xf_ffff]);

        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert_eq!(card.writes, []);
    });
}

#[test]
fn a_failed_step_is_named_and_rolled_back() {
    let ok = |_: &mut Card| Ok(());
    let check = |change: fn(&mut Card), error: Error, stage: Stage| {
        let mut card = Card::new();
        change(&mut card);
        with_images(&mut card, ok, |card, session, unload, result| {
            assert_eq!(result, Err(error));
            card.assert_restored();
            assert_eq!(card.note_values(note::FAILED_STAGE), [stage as u32]);
            let errno = error.errno() as u32;
            assert_eq!(card.note_values(note::FAILED_ERROR), [errno]);
            card.writes.clear();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert_eq!(card.writes, []);
        });
    };
    check(
        |card| card.stuck = Some(0x3_fe00_0100),
        Error::Memory,
        Stage::Memory,
    );
    check(
        |card| card.set(PMU + 0x108, 0),
        Error::Firmware,
        Stage::PmuProof,
    );
    check(
        |card| card.set(PTOP_DEVICE_INFO + 20, 0),
        Error::Absent,
        Stage::Reset,
    );
    check(
        |card| card.load_mailbox = 0x10,
        Error::Refused,
        Stage::AcrLoad,
    );
    check(|card| card.load_mailbox = 7, Error::Acr(7), Stage::AcrLoad);
    check(
        |card| card.load_hangs = true,
        Error::Timeout,
        Stage::AcrLoad,
    );
    check(
        |card| card.limit_error = 0x100,
        Error::Fault,
        Stage::AcrLoad,
    );
    check(
        |card| card.fecs_answers = false,
        Error::Timeout,
        Stage::Falcons,
    );

    let mut card = Card::new();
    let fail = |_: &mut Card| Err(Error::Timeout);
    with_images(&mut card, fail, |card, _, _, result| {
        assert_eq!(result, Err(Error::Timeout));
        card.assert_restored();
        assert_eq!(card.note_values(note::FAILED_STAGE), [8]);
        // The ACR never ran, so nothing is unloaded.
        assert_eq!(card.note_values(note::ACR_MAILBOX), []);
    });
}

#[test]
fn a_protected_card_is_left_alone() {
    for regions in [[0x100, 0x100, 0, 0], [0, 0, 0x3fe_0000, 0x3fe_0200]] {
        let mut card = Card::new();
        card.regions = regions;
        with_images(
            &mut card,
            |_| unreachable!(),
            |card, session, unload, result| {
                assert_eq!(result, Err(Error::Protected));
                assert!(session.still_protected());
                assert_eq!(stop(card, session, Some(unload)), Ok(()));
                assert!(card.writes.iter().all(|write| write.0 == WPR_INFO));
                assert!(card.memory.is_empty());
            },
        );
    }
}

#[test]
fn a_card_in_use_is_left_alone() {
    let start_with = |register, value| {
        let mut card = Card::new();
        card.set(register, value);
        let mut outcome = Ok(());
        with_images(
            &mut card,
            |_| Ok(()),
            |card, session, unload, result| {
                outcome = result.map(|_| ());
                if outcome.is_err() {
                    assert!(!session.still_protected());
                    assert_eq!(stop(card, session, Some(unload)), Ok(()));
                    assert!(card.writes.iter().all(|write| write.0 == WPR_INFO));
                    assert!(card.memory.is_empty());
                    assert_eq!(card.note_values(note::FAILED_STAGE), [11]);
                }
            },
        );
        (outcome, card.note_values(note::BUSY_RUNLIST))
    };
    // Entries or a pending update, on the graphics and on the copy runlist.
    for (register, value) in [(0x2284, 1), (0x2284, 0x0010_0000), (0x2294, 0x0300_0002)] {
        let refused = (Err(Error::Busy), vec![value]);
        assert_eq!(start_with(register, value), refused, "{register:#x}");
    }
    // BAR1, then its USERD window.
    for (register, value) in [(0x1704, 0x8001_0000), (0x2254, 0x1000_ff00)] {
        let refused = (Err(Error::Busy), vec![]);
        assert_eq!(start_with(register, value), refused, "{register:#x}");
    }
    assert_eq!(start_with(0x2284, 0xbadf_1100).0, Err(Error::Fault));
    // An idle runlist with other bits, one that no engine has, and addresses without the enable.
    for (register, value) in [
        (0x2284, 0x0300_0000),
        (0x228c, 5),
        (0x1704, 0x0001_0000),
        (0x2254, 0x0000_ff00),
    ] {
        assert_eq!(start_with(register, value), (Ok(()), vec![]));
    }
}

#[test]
fn a_failed_unload_is_tried_once_more() {
    const FAILED: u32 = -5i32 as u32;
    let check = |change: &dyn Fn(&mut Card), result: Result<(), Error>, tries: &[u32]| {
        let mut card = Card::new();
        change(&mut card);
        with_images(
            &mut card,
            |_| Ok(()),
            |card, session, unload, started| {
                assert!(started.is_ok());
                assert!(!session.still_protected());
                assert_eq!(stop(card, session, Some(unload)), result);
                assert_eq!(card.note_values(note::UNLOAD_RESULT), tries);
                assert_eq!(card.protected(), result.is_err());
                assert_eq!(session.still_protected(), result.is_err());
                assert!(!card.code_pulled_away);
                // Everything else is put back in any case.
                assert_eq!(card.get(PMC_ENABLE), PMC);
                for (register, value) in MMU {
                    assert_eq!(card.get(register), value);
                }
                let bits = match (result, tries) {
                    (Ok(()), _) => 0,
                    (_, [.., 0]) => 1 << 3,
                    _ => 1 << 2 | 1 << 3,
                };
                assert_eq!(card.note_values(note::STOP_FAILURES), [bits]);
            },
        );
    };
    check(
        &|card| card.unload_mailboxes = vec![9],
        Ok(()),
        &[FAILED, 0],
    );
    check(
        &|card| card.unload_mailboxes = vec![9, 7],
        Err(Error::Acr(7)),
        &[FAILED, FAILED],
    );
    check(
        &|card| card.unload_does_nothing = true,
        Err(Error::Protected),
        &[0, 0],
    );
    check(
        &|card| card.unload_mailboxes = vec![0x10],
        Err(Error::Refused),
        &[FAILED],
    );
}

#[test]
fn without_an_unload_image_the_falcons_still_stop() {
    let mut card = Card::new();
    with_images(
        &mut card,
        |_| Ok(()),
        |card, session, _, started| {
            assert!(started.is_ok());
            card.writes.clear();
            assert_eq!(stop(card, session, None), Err(Error::Firmware));
            assert_eq!(card.writes[0], (PMC_ENABLE, PMC_BITS & !0x1100));
            assert!(!card.pmu_live);
            assert!(card.protected() && session.still_protected());
            // Only the load ran.
            assert_eq!(card.note_values(note::ACR_MAILBOX), [0]);
            let bits = 1 << 2 | 1 << 3;
            assert_eq!(card.note_values(note::STOP_FAILURES), [bits]);
            assert_eq!(card.get(PMC_ENABLE), PMC);
            for (register, value) in MMU {
                assert_eq!(card.get(register), value);
            }
        },
    );
}

#[test]
fn a_failed_start_says_when_the_region_stays_protected() {
    for (mailboxes, protected) in [(vec![9], false), (vec![9, 9], true)] {
        let mut card = Card::new();
        card.fecs_answers = false;
        card.unload_mailboxes = mailboxes;
        with_images(
            &mut card,
            |_| Ok(()),
            |card, session, _, result| {
                assert_eq!(result, Err(Error::Timeout));
                assert_eq!(card.protected(), protected);
                assert_eq!(session.still_protected(), protected);
            },
        );
    }
}

#[test]
fn the_debug_fuse_needs_a_running_pmu() {
    for (fuse, expected) in [
        (0x0010_0000, Ok(true)),
        (0x0000_0001, Ok(false)),
        (0xbadf_1100, Err(Error::Fault)),
    ] {
        let mut card = Card::new();
        card.regs.insert(PMU + 0xc08, fuse);
        assert_eq!(pmu_debug(&mut card), expected);
        assert!(card.writes.is_empty());
    }
    let mut card = Card::new();
    card.regs.insert(PMC_ENABLE, PMC & !PMC_ENABLE_PMU);
    assert_eq!(pmu_debug(&mut card), Err(Error::Absent));
}

#[test]
fn page_tables_map_the_code_window_and_nothing_else() {
    let layout = Layout::new(VRAM).unwrap();
    let mut tables = vec![0xee; TABLE_BYTES];
    layout.page_tables(&mut tables).unwrap();
    let mut card = Card::new();
    let words = tables.as_chunks::<4>().0;
    for (at, word) in (layout.instance()..).step_by(4).zip(words) {
        card.memory.insert(at, le::u32(word, 0));
    }
    card.regs
        .insert(PMU + 0x480, 1 << 30 | (layout.instance() >> 12) as u32);
    for offset in [0, 0x1000, 0xfffc] {
        assert_eq!(card.translate(CODE_VA + offset), layout.code() + offset);
    }
    let entries = tables.as_chunks::<8>().0.iter();
    assert_eq!(
        entries.filter(|entry| **entry != [0; 8]).count(),
        2 + 4 + 16
    );
    let short = &mut tables[..0x5000];
    assert_eq!(layout.page_tables(short), Err(Error::Firmware));
}
