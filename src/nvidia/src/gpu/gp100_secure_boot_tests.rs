extern crate std;
use super::super::{
    gp100_acr::tests::{bootloader, early_release, Records},
    pmu_fbq::{
        tests::{init_message, message_element},
        Transport, COMMAND_ELEMENT, LPQ_OFFSET, MESSAGE_ELEMENT, MSGQ_HEAD, MSGQ_OFFSET, MSGQ_TAIL,
        REQUEST_OFFSET,
    },
    pmu_irq_service::{BIT_HALT, BIT_MESSAGE, IRQSTAT},
};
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
    /// The first register the PMU's reset reads is hidden while `pmu_live`.
    pmu_hides: bool,
    /// The PMU's bit of `NV_PMC_ENABLE` cannot be cleared.
    pmu_stays_on: bool,
    /// The unload answers 0 and releases nothing.
    unload_does_nothing: bool,
    /// The load protects the region and then never halts.
    load_hangs: bool,
    /// The PMU was started and not reset since.
    pmu_live: bool,
    unload_ran: bool,
    /// How many PMU resets after the unload leave its memory scrubbing.
    slow_resets: u32,
    /// A register that does not answer.
    dead: Option<u32>,
    /// A write to the ACR's code page came while `pmu_live`.
    code_pulled_away: bool,
    /// Added to the limit the load sets.
    limit_error: u32,
    fecs_answers: bool,
    /// A video memory word that does not keep writes.
    stuck: Option<u64>,
    /// The PMU's own firmware, for the 580 images.
    rtos: Option<Rtos>,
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
            pmu_hides: false,
            pmu_stays_on: false,
            unload_does_nothing: false,
            load_hangs: false,
            pmu_live: false,
            unload_ran: false,
            slow_resets: 0,
            dead: None,
            code_pulled_away: false,
            limit_error: 0,
            fecs_answers: true,
            stuck: None,
            rtos: None,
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
        if self.rtos.is_some() && self.word(descriptor + 0x21c) == 2 {
            return self.run_580_load(descriptor);
        }
        assert_eq!(self.data_port, BOOT_DESCRIPTOR_WORDS);
        let load = self.word(descriptor + 0x20c) == 2;
        let mailbox = if load {
            if self.load_mailbox == 0 {
                let end = self.word(descriptor + 0x214);
                self.regions[0] = self.word(descriptor + 0x210);
                self.regions[1] = end - 0x200 + self.limit_error;
            }
            self.load_mailbox
        } else {
            self.unload_ran = true;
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

    /// Protects the region of a version-1 descriptor and leaves the PMU ready for its firmware.
    fn run_580_load(&mut self, descriptor: u64) {
        assert_eq!(self.data_port, BOOT_DESCRIPTOR_WORDS + 2);
        assert_eq!(self.data[BOOT_DESCRIPTOR_WORDS..][..2], [0, 0]);
        let fields = [0x210, 0x228, 0x22c, 0x230, 0x234].map(|at| self.word(descriptor + at));
        assert_eq!(fields, [1, 1, 0xc, 0xc, 2]);
        let [start, end, shadow] = [0x220, 0x224, 0x238].map(|at| self.word(descriptor + at));
        assert_eq!((end - start, start - shadow), (0x1000, 0x1000));
        self.regions[..2].copy_from_slice(&[start, end - 0x200]);
        self.set(PMU + MAILBOX0, 0);
        self.set(PMU + CPUCTL, 0x50);
        let fault = self.rtos.as_ref().unwrap().fault;
        let handed_over = fault != Fault::NotHandedOver;
        self.set(PMU + 0x240, if handed_over { 0x7021 } else { 0x3000 });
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
        if let (true, Some(rtos)) = (self.pmu_live, &self.rtos) {
            let after = self.clock - rtos.started_at;
            let due = matches!(rtos.fault, Fault::Voltage(ms) if after >= ms * 1_000_000);
            if due && register == pmu_start::VOLTAGE[0].0 && self.get(MSGQ_HEAD) != 0 {
                self.change_voltage();
            }
        }
        if self.dead == Some(register) {
            return Err(NvStatus(0x40));
        }
        Ok(match register {
            WPR_INFO => {
                let index = self.get(WPR_INFO) & 0xf;
                let bound = self.regions.get(index.wrapping_sub(2) as usize);
                bound.copied().unwrap_or(0) & 0xffff_ff00 | index
            }
            0x70_0000..0x80_0000 => self.word(self.window(register)),
            0x7_0000 => 0,
            0x10_a1c4 => {
                self.data_port += 1;
                self.data[self.data_port - 1]
            }
            0x10_a048 if self.pmu_hides && self.pmu_live => 0xbadf_1100,
            _ => self.get(register),
        })
    }

    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if (0x70_0000..0x80_0000).contains(&register) {
            let address = self.window(register);
            let layout = match self.rtos {
                Some(_) => Layout::with_pmu_firmware(VRAM),
                None => Layout::new(VRAM),
            };
            let code = layout.unwrap().code();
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
            PMC_ENABLE if self.pmu_stays_on && value & PMC_ENABLE_PMU == 0 => {
                self.regs.insert(PMC_ENABLE, value | PMC_ENABLE_PMU);
            }
            PMC_ENABLE if value & PMC_ENABLE_PMU == 0 => {
                self.regs.insert(PMU + 0x20c, 0);
                self.regs.insert(PMU + CPUCTL, 0);
                self.regs.insert(PMU + 0x240, 0);
                self.regs.insert(IRQSTAT, 0);
                let slow = self.unload_ran && self.slow_resets > 0;
                self.slow_resets -= u32::from(slow);
                self.regs.insert(PMU + DMACTL, u32::from(slow) << 1);
                self.pmu_live = false;
            }
            // The bind trigger, then its acknowledge.
            0x10_a480 => self.set(PMU + 0x20c, 5 << 12),
            0x10_a058 => self.set(PMU + 0x20c, 0),
            0x10_a1c0 => self.data_port = 0,
            0x10_a1c4 => {
                let fault = self.rtos.as_ref().map(|rtos| rtos.fault);
                let ready = self.get(PMU + 0x240) & 3 == 1;
                let lost = fault == Some(Fault::Arguments) && ready && self.data_port == 7;
                self.data[self.data_port] = if lost { 0 } else { value };
                self.data_port += 1;
            }
            0x10_a100 if value == 2 => self.run_pmu(),
            0x10_a130 if value == 2 => self.run_firmware(),
            0x10_a004 => self.set(IRQSTAT, 0),
            0x10_a4a4 => self.take_command(value),
            // The PMU sees a flush through at once.
            0x7_0000 => {}
            0x40_9130 if self.fecs_answers => {
                let fault = self.rtos.as_ref().map(|rtos| rtos.fault);
                if fault == Some(Fault::VoltageWithFecs) {
                    self.change_voltage();
                }
                self.set(FECS_MAILBOX0, 1);
            }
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
    let mut tables = vec![0xee; layout.table_bytes()];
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
    let result = start(card, &mut session, layout, &images, None, init);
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
fn a_card_whose_region_bounds_do_not_read_counts_as_protected() {
    let mut card = Card::new();
    card.dead = Some(WPR_INFO);
    with_images(
        &mut card,
        |_| unreachable!(),
        |card, session, unload, result| {
            assert_eq!(result, Err(Error::Register(NvStatus(0x40))));
            assert!(session.still_protected());
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(card.writes.iter().all(|write| write.0 == WPR_INFO));
            assert!(card.memory.is_empty());
        },
    );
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
fn only_the_pmu_reset_is_repeated_when_the_unload_worked() {
    const FAILED: u32 = -110i32 as u32;
    for (slow_resets, result, tries) in [
        (1, Ok(()), [FAILED, 0]),
        (2, Err(Error::Timeout), [FAILED, FAILED]),
    ] {
        let mut card = Card::new();
        card.slow_resets = slow_resets;
        with_images(
            &mut card,
            |_| Ok(()),
            |card, session, unload, started| {
                assert!(started.is_ok());
                assert_eq!(stop(card, session, Some(unload)), result);
                // One load and one unload.
                assert_eq!(card.note_values(note::ACR_MAILBOX), [0, 0]);
                assert_eq!(card.note_values(note::UNLOAD_RESULT), tries);
                assert!(!card.protected() && !session.still_protected());
                let failed = u32::from(result.is_err()) << 2;
                assert_eq!(card.note_values(note::STOP_FAILURES), [failed]);
                assert_eq!(card.get(PMC_ENABLE), PMC);
            },
        );
    }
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
fn a_pmu_that_hides_its_registers_is_reset_all_the_same() {
    for load_hangs in [false, true] {
        let mut card = Card::new();
        card.pmu_hides = true;
        card.load_hangs = load_hangs;
        with_images(
            &mut card,
            |_| Ok(()),
            |card, session, unload, started| {
                if load_hangs {
                    // The rollback of the failed start.
                    assert_eq!(started, Err(Error::Timeout));
                } else {
                    assert!(started.is_ok() && card.protected());
                    assert_eq!(card.read32(PMU + 0x048), Ok(0xbadf_1100));
                    assert_eq!(stop(card, session, Some(unload)), Ok(()));
                }
                card.assert_restored();
                assert!(!card.pmu_live && !session.still_protected());
                assert_eq!(card.note_values(note::UNLOAD_RESULT), [0]);
                assert_eq!(card.note_values(note::STOP_FAILURES), [0]);
            },
        );
    }
}

#[test]
fn a_pmu_that_stays_on_was_not_reset() {
    let mut card = Card::new();
    card.pmu_stays_on = true;
    with_images(
        &mut card,
        |_| unreachable!(),
        |card, _, _, result| {
            assert_eq!(result, Err(Error::Fault));
            let stage = Stage::PmuProof as u32;
            assert_eq!(card.note_values(note::FAILED_STAGE), [stage]);
            assert!(!card.protected());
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

/// The voltage words of a Tesla P100 at rest: both regulators at 668.75 mV.
const VOLTAGE_AT_REST: pmu_start::Voltage = [
    0xa0, 0x50, 0xa0, 0x3b, 0x3000, 0x2000, 0x3000, 0x2000, 0x3000, 0x2000, 0x3000,
];
const BOOT_VECTOR: u32 = 0x100;

/// What the PMU's firmware does wrong.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Fault {
    #[default]
    None,
    /// The ACR leaves the PMU without its light-secure mode.
    NotHandedOver,
    Silent,
    /// The first message is no INIT message.
    Garbage,
    /// INIT with a firmware error.
    BadStatus,
    /// No answer to request `.0`.
    NoReply(usize),
    /// An error in the answer to request `.0`.
    Refuses(usize),
    /// An event comes instead of the answer to request `.0`.
    Event(usize),
    /// The PMU halts at request `.0`.
    Halts(usize),
    /// The voltage moves `.0` ms after the start.
    Voltage(u64),
    /// The voltage moves with request `.0`.
    VoltageAt(usize),
    /// The voltage moves as FECS starts.
    VoltageWithFecs,
    /// One word of the arguments does not reach the PMU's memory.
    Arguments,
}

/// The PMU's firmware as far as three requests reach.
#[derive(Default)]
struct Rtos {
    fault: Fault,
    /// Unit, function and the first parameter of every request, and its reset flag.
    requests: Vec<(u8, u8, u32, u8)>,
    messages: u32,
    started_at: u64,
}

impl Card {
    /// A card for the 580 images.
    fn with_firmware(fault: Fault) -> Self {
        let mut card = Self::new();
        card.rtos = Some(Rtos {
            fault,
            ..Rtos::default()
        });
        // 16 KiB of instruction and of data memory.
        card.set(PMU + 0x108, 0x40 | 0x40 << 9);
        for ((register, _), value) in pmu_start::VOLTAGE.into_iter().zip(VOLTAGE_AT_REST) {
            card.set(register, value);
        }
        card
    }

    fn surface_put(&mut self, offset: u32, bytes: &[u8]) {
        let at = self.translate(pmu_start::SURFACE_VA + u64::from(offset));
        for (at, word) in (at..).step_by(4).zip(bytes.as_chunks::<4>().0) {
            self.memory.insert(at, le::u32(word, 0));
        }
    }

    fn surface_get(&self, offset: u32) -> u32 {
        self.word(self.translate(pmu_start::SURFACE_VA + u64::from(offset)))
    }

    fn change_voltage(&mut self) {
        self.set(pmu_start::VOLTAGE[3].0, VOLTAGE_AT_REST[3] + 1);
    }

    fn post(&mut self, message: &[u8]) {
        let rtos = self.rtos.as_mut().unwrap();
        let index = rtos.messages;
        rtos.messages += 1;
        self.surface_put(MSGQ_OFFSET + index * MESSAGE_ELEMENT, message);
        self.set(MSGQ_HEAD, index + 1);
        self.set(IRQSTAT, BIT_MESSAGE);
    }

    /// The PMU's CPU starts at the boot vector of the region image.
    fn run_firmware(&mut self) {
        assert!(self.protected(), "the firmware starts inside the region");
        self.pmu_live = true;
        self.set(PMU + CPUCTL, 0x40);
        let surface = self.translate(pmu_start::SURFACE_VA);
        assert_eq!(u64::from(self.surface_get(0x1_0600)), surface & 0xffff_ffff);
        assert_eq!(u64::from(self.surface_get(0x1_0604)), surface >> 32);
        assert_eq!(self.data[0], 27_000_000);
        assert_eq!(self.data[7..12], [0x400_0000, 0, 0x2020_7a00, 4, 0]);
        let now = self.clock;
        let rtos = self.rtos.as_mut().unwrap();
        rtos.started_at = now;
        let message = match rtos.fault {
            Fault::Silent => return,
            Fault::Garbage => [7; 64],
            Fault::BadStatus => init_message(&[("status".into(), 1)].into()),
            _ => init_message(&BTreeMap::new()),
        };
        self.post(&message);
    }

    /// A command queue's head moved: take the command and answer it.
    fn take_command(&mut self, head: u32) {
        let element = LPQ_OFFSET + (head - 1) * COMMAND_ELEMENT;
        let sequence = (self.surface_get(element + 8) >> 24) as u8;
        let request = element + REQUEST_OFFSET;
        let word = self.surface_get(request);
        let parameter = self.surface_get(request + 0x10);
        let flag = self.surface_get(request + 0x14) as u8;
        assert_eq!(self.get(0x7_0000), 1, "flushed first");
        let rtos = self.rtos.as_mut().unwrap();
        let index = rtos.requests.len();
        let call = ((word >> 8) as u8, (word >> 16) as u8, parameter, flag);
        rtos.requests.push(call);
        let number = index as u16 + 1;
        let answer = message_element(0x0f, 0x18, 0x14, 0x0f, 4, sequence, 0, number, 0);
        match rtos.fault {
            Fault::NoReply(at) if at == index => return,
            Fault::Halts(at) if at == index => return self.set(IRQSTAT, BIT_HALT),
            Fault::Event(at) if at == index => {
                let event = message_element(0x0a, 0x18, 0x14, 0x0a, 3, 0, 0, number, 0);
                return self.post(&event);
            }
            Fault::Refuses(at) if at == index => {
                let status = self.surface_get(request + 4) | 1 << 8;
                self.surface_put(request + 4, &status.to_le_bytes());
            }
            Fault::VoltageAt(at) if at == index => self.change_voltage(),
            _ => {}
        }
        self.post(&answer);
    }

    fn requests(&self) -> &[(u8, u8, u32, u8)] {
        &self.rtos.as_ref().unwrap().requests
    }
}

/// Region, FECS, GPCCS: `RM_PMU_UNIT_ACR` functions 0 and 2.
const THREE_REQUESTS: [(u8, u8, u32, u8); 3] = [(10, 0, 1, 0), (10, 2, 2, 1), (10, 2, 3, 1)];

/// Runs `start` with the 580 route's images, then `then`.
fn with_firmware(
    card: &mut Card,
    then: impl FnOnce(&mut Card, &mut Session, Unload<'_>, Result<ContextSizes, Error>),
) {
    let (records, ucode, boot) = (Records::new(), early_release(), bootloader());
    let load_firmware = AcrFirmware::from_records(&records.get(), &boot).unwrap();
    let unload_firmware = AcrFirmware::parse(&ucode, &boot).unwrap();
    let layout = Layout::with_pmu_firmware(VRAM).unwrap();
    let (shadow, wpr, bytes) = (
        layout.shadow().unwrap(),
        layout.wpr(),
        layout.region_bytes(),
    );
    let mut load = vec![0; load_firmware.image_size()];
    load_firmware
        .load_image_with_shadow(shadow, wpr, bytes, false, &mut load)
        .unwrap();
    let mut image = vec![0; unload_firmware.image_size()];
    unload_firmware.unload_image(false, &mut image).unwrap();
    let mut tables = vec![0xee; layout.table_bytes()];
    layout.page_tables(&mut tables).unwrap();
    let region: Vec<u8> = (0..bytes).map(|at| (at >> 8) as u8).collect();
    let unload = Unload {
        image: &image,
        firmware: &unload_firmware,
    };
    let images = Images {
        region: &region,
        tables: &tables,
        load: &load,
        load_firmware: &load_firmware,
        unload,
    };
    let mut transport = Transport::default();
    let pmu = PmuFirmware {
        boot_vector: BOOT_VECTOR,
        transport: &mut transport,
    };
    let mut session = Session::default();
    let init = |_: &mut Card| Ok(());
    let result = start(card, &mut session, layout, &images, Some(pmu), init);
    assert!(!transport.is_ready());
    then(card, &mut session, unload, result);
}

fn writes_to(card: &Card, registers: core::ops::Range<u32>) -> usize {
    let writes = card.writes.iter();
    writes.filter(|write| registers.contains(&write.0)).count()
}

#[test]
fn the_580_layout_stays_in_the_guard_above_the_allocator() {
    for vram in [512 << 20, (512 << 20) + 0x1_1000, 12 << 30, VRAM] {
        let layout = Layout::with_pmu_firmware(vram).unwrap();
        let shadow = layout.shadow().unwrap();
        assert!(shadow >= legacy_vram_window(vram).0, "{vram:#x}");
        assert_eq!(layout.wpr() - shadow, 0x10_0000);
        assert_eq!(shadow % 0x4_0000, 0);
        let parts = [
            (shadow, 0x20_0000),
            (layout.code(), CODE_BYTES as u64),
            (layout.instance(), PMU_TABLE_BYTES as u64),
            (layout.mmu_write(), MMU_BUFFER_BYTES),
            (layout.mmu_read(), MMU_BUFFER_BYTES),
            (layout.surface(), pmu_start::SURFACE_BYTES),
            (vram, 0),
        ];
        for pair in parts.windows(2) {
            assert!(pair[0].0 + pair[0].1 <= pair[1].0, "{pair:x?}");
        }
        assert_eq!(layout.surface() % 0x1000, 0);
    }
    assert_eq!(Layout::with_pmu_firmware((512 << 20) - 1), None);
    assert_eq!(Layout::new(VRAM).unwrap().shadow(), None);
}

#[test]
fn the_580_page_tables_map_the_code_and_the_surface() {
    let layout = Layout::with_pmu_firmware(VRAM).unwrap();
    let mut tables = vec![0xee; layout.table_bytes()];
    layout.page_tables(&mut tables).unwrap();
    let mut card = Card::new();
    let words = tables.as_chunks::<4>().0;
    for (at, word) in (layout.instance()..).step_by(4).zip(words) {
        card.memory.insert(at, le::u32(word, 0));
    }
    let bound = 1 << 30 | (layout.instance() >> 12) as u32;
    card.regs.insert(PMU + 0x480, bound);
    assert_eq!(card.translate(CODE_VA + 0xfffc), layout.code() + 0xfffc);
    // The first page, both sides of the border between its two tables, the last page.
    for offset in [0, 0x1f_f000, 0x20_0000, 0x20_7000] {
        let at = card.translate(pmu_start::SURFACE_VA + offset);
        assert_eq!(at, layout.surface() + offset);
    }
    let entries = tables.as_chunks::<8>().0.iter();
    let pages = 16 + 0x208;
    let used = entries.filter(|entry| **entry != [0; 8]).count();
    assert_eq!(used, 2 + 4 + 2 + pages);
}

#[test]
fn the_pmu_firmware_gets_three_requests_and_runs_until_the_stop() {
    let mut card = Card::with_firmware(Fault::None);
    with_firmware(&mut card, |card, session, unload, result| {
        assert_eq!(result.map(|sizes| sizes.main), Ok(0x15_c600));
        assert_eq!(card.requests(), THREE_REQUESTS);
        assert!(card.pmu_live && card.protected());
        assert_eq!(card.regions[..2], [0x3fe_1000, 0x3fe_1e00]);
        // The region and its copy hold the same image.
        for offset in [0, 0x100, 0xf_fffc] {
            let (wpr, shadow) = (session.layout.wpr(), session.layout.shadow().unwrap());
            assert_eq!(card.word(wpr + offset), card.word(shadow + offset));
        }
        let order = [
            (PMU + CPUCTL, 2),
            (PMU + 0x104, BOOT_VECTOR),
            (PMU + 0x130, 2),
            (PMU + 0x004, BIT_MESSAGE),
            (MSGQ_TAIL, 1),
            (0x10_a4a4, 1),
            (0x10_a4a4, 2),
            (0x10_a4a4, 3),
            (GPCCS + 0x130, 2),
            (FECS + 0x130, 2),
        ]
        .map(|write| card.position(write));
        assert!(order.is_sorted(), "{order:?}");
        let stages = [11, 0, 1, 2, 3, 5, 8, 9, 12, 13, 10];
        assert_eq!(card.note_values(note::STAGE), stages);
        let steps: Vec<u32> = (1..=13).collect();
        assert_eq!(card.note_values(note::LOAD_STAGE), steps);
        assert_eq!(card.note_values(note::VOLTAGE_BEFORE), VOLTAGE_AT_REST);
        assert_eq!(card.note_values(note::PMU_FIRST_MESSAGE), [0]);
        assert_eq!(card.note_values(note::REGION_REQUEST), [0]);
        assert_eq!(card.note_values(note::BOOTSTRAP_REQUEST), [0, 0]);
        assert_eq!(card.note_values(note::PMU_BIND_REPAIRED), [0]);
        assert_eq!(card.note_values(note::PMU_ARGUMENTS_WRONG), [0]);
        assert_eq!(card.note_values(note::PMU_MESSAGES), [0, 0]);
        assert_eq!(card.note_values(note::PMU_INTERRUPTS).len(), 1);
        assert!(card.note_values(note::VOLTAGE_CHECKS)[0] > 300);

        let reads = card.requests().len();
        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
        assert!(!card.pmu_live && !session.distrusted());
        // The PMU is reset before anything else changes, and gets no further request.
        let first = card.writes.iter().find(|write| write.0 == PMC_ENABLE);
        assert_eq!(first, Some(&(PMC_ENABLE, PMC_BITS & !PMC_ENABLE_PMU)));
        assert_eq!(card.requests().len(), reads);
        assert_eq!(card.note_values(note::STOP_FAILURES), [0]);
        assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert_eq!(card.writes, []);
    });
}

#[test]
fn the_voltage_registers_are_only_read() {
    for fault in [Fault::None, Fault::Voltage(500), Fault::Silent] {
        let mut card = Card::with_firmware(fault);
        with_firmware(&mut card, |card, session, unload, _| {
            let _ = stop(card, session, Some(unload));
        });
        // NVIDIA's thermal, fan and voltage registers, and the clock tree.
        assert_eq!(writes_to(&card, 0x2_0000..0x2_1000), 0, "{fault:?}");
        assert_eq!(writes_to(&card, 0x13_0000..0x13_8000), 0, "{fault:?}");
        assert_eq!(writes_to(&card, 0xe000..0xf000), 0, "{fault:?}");
        // The GPIO lines and their update trigger.
        assert_eq!(writes_to(&card, 0xd600..0xd700), 0, "{fault:?}");
    }
}

#[test]
fn both_voltage_regulators_are_compared() {
    let mut card = Card::with_firmware(Fault::None);
    let mut before = [0; pmu_start::VOLTAGE.len()];
    assert_eq!(pmu_start::voltage(&mut card, &mut before), Ok(()));
    assert_eq!(before, VOLTAGE_AT_REST);
    // The level read back from a pin and the trigger of a duty are no settings.
    card.set(0xd610, 0x7000);
    card.set(0x2_0344, 0x8000_0050);
    card.set(0x2_034c, 0x8000_003b);
    assert_eq!(pmu_start::check_voltage(&mut card, &before), Ok(()));
    assert!(card.writes.is_empty() && card.notes.is_empty());
    for (index, (register, _)) in pmu_start::VOLTAGE.into_iter().enumerate() {
        let bit = if index < 4 { 1 } else { 1 << 12 };
        for value in [VOLTAGE_AT_REST[index] ^ bit, 0xbadf_1100, u32::MAX] {
            card.writes.clear();
            card.set(register, value);
            let checked = pmu_start::check_voltage(&mut card, &before);
            assert_eq!(checked, Err(Error::Voltage), "{register:#x} {value:#x}");
            // The PMU was reset, and that is all.
            card.position((PMC_ENABLE, PMC & !PMC_ENABLE_PMU));
            assert_eq!(card.get(register), value);
        }
        card.set(register, VOLTAGE_AT_REST[index]);
        assert_eq!(pmu_start::check_voltage(&mut card, &before), Ok(()));
    }
}

#[test]
fn an_unexpected_pmu_firmware_is_stopped_and_rolled_back() {
    const PMU_STAGE: Stage = Stage::PmuFirmware;
    const REQUESTS: Stage = Stage::Requests;
    for (fault, error, stage, requests) in [
        (Fault::NotHandedOver, Error::PmuFirmware, PMU_STAGE, 0),
        (Fault::Arguments, Error::Fault, PMU_STAGE, 0),
        (Fault::Silent, Error::Timeout, PMU_STAGE, 0),
        (Fault::Garbage, Error::PmuFirmware, PMU_STAGE, 0),
        (Fault::BadStatus, Error::PmuFirmware, PMU_STAGE, 0),
        (Fault::NoReply(0), Error::Timeout, REQUESTS, 1),
        (Fault::Refuses(0), Error::PmuFirmware, REQUESTS, 1),
        (Fault::NoReply(1), Error::Timeout, REQUESTS, 2),
        (Fault::Refuses(2), Error::PmuFirmware, REQUESTS, 3),
        (Fault::Event(1), Error::PmuFirmware, REQUESTS, 2),
        (Fault::Halts(1), Error::PmuFirmware, REQUESTS, 2),
    ] {
        let mut card = Card::with_firmware(fault);
        with_firmware(&mut card, |card, session, unload, result| {
            assert_eq!(result, Err(error), "{fault:?}");
            assert_eq!(card.requests(), &THREE_REQUESTS[..requests], "{fault:?}");
            card.assert_restored();
            assert!(!card.pmu_live && !session.still_protected());
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [stage as u32], "{fault:?}");
            assert_eq!(card.note_values(note::STOP_FAILURES), [0], "{fault:?}");
            // Only the damaged argument block comes before the firmware starts and is not its doing.
            assert_eq!(session.distrusted(), fault != Fault::Arguments, "{fault:?}");
            card.writes.clear();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert_eq!(card.writes, []);
        });
    }
}

#[test]
fn a_card_is_distrusted_once_the_firmware_ran_and_something_failed() {
    // FECS never answers, on both routes.
    let mut card = Card::with_firmware(Fault::None);
    card.fecs_answers = false;
    with_firmware(&mut card, |card, session, _, result| {
        assert_eq!(result, Err(Error::Timeout));
        assert!(session.distrusted());
        card.assert_restored();
    });
    let mut card = Card::new();
    card.fecs_answers = false;
    with_images(
        &mut card,
        |_| Ok(()),
        |_, session, _, result| {
            assert_eq!(result, Err(Error::Timeout));
            assert!(!session.distrusted());
        },
    );
    // The PMU cannot be stopped.
    let mut card = Card::with_firmware(Fault::None);
    with_firmware(&mut card, |card, session, unload, result| {
        assert!(result.is_ok() && !session.distrusted());
        card.pmu_stays_on = true;
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Fault));
        let bits = 1 << 5 | 1 << 2 | 1 << 3;
        assert_eq!(card.note_values(note::STOP_FAILURES), [bits]);
        assert!(session.distrusted() && session.still_protected());
    });
}

#[test]
fn a_failure_after_a_good_start_distrusts_only_a_card_whose_firmware_ran() {
    let mut card = Card::with_firmware(Fault::None);
    with_firmware(&mut card, |card, session, unload, result| {
        assert!(result.is_ok() && !session.distrusted());
        assert_eq!(stop_after_failure(card, session, Some(unload)), Ok(()));
        assert!(session.distrusted() && !session.still_protected());
        card.assert_restored();
    });
    // The voltage is still compared on the way out.
    let mut card = Card::with_firmware(Fault::None);
    with_firmware(&mut card, |card, session, unload, result| {
        assert!(result.is_ok());
        card.change_voltage();
        let stopped = stop_after_failure(card, session, Some(unload));
        assert_eq!(stopped, Err(Error::Voltage));
        assert!(session.distrusted());
    });
    let mut card = Card::new();
    with_images(
        &mut card,
        |_| Ok(()),
        |card, session, unload, result| {
            assert!(result.is_ok());
            assert_eq!(stop_after_failure(card, session, Some(unload)), Ok(()));
            assert!(!session.distrusted());
        },
    );
}

#[test]
fn firmware_that_hides_the_pmu_is_stopped_all_the_same() {
    for fault in [Fault::None, Fault::Voltage(500), Fault::Silent] {
        let mut card = Card::with_firmware(fault);
        card.pmu_hides = true;
        with_firmware(&mut card, |card, session, unload, result| {
            assert_eq!(result.is_ok(), fault == Fault::None);
            assert_eq!(card.pmu_live, result.is_ok());
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(!card.pmu_live && !card.protected());
            assert!(!session.still_protected());
        });
    }
}

#[test]
fn a_voltage_change_stops_the_pmu() {
    for (fault, stage, requests) in [
        (Fault::Voltage(0), Stage::PmuFirmware, 0),
        (Fault::Voltage(1900), Stage::PmuFirmware, 0),
        (Fault::VoltageAt(0), Stage::Requests, 1),
        (Fault::VoltageAt(2), Stage::Requests, 3),
        (Fault::VoltageWithFecs, Stage::Falcons, 3),
    ] {
        let mut card = Card::with_firmware(fault);
        with_firmware(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(Error::Voltage), "{fault:?}");
            assert_eq!(card.requests().len(), requests, "{fault:?}");
            assert!(!card.pmu_live && !card.protected());
            assert!(!session.still_protected() && session.distrusted());
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [stage as u32], "{fault:?}");
            // The words as found then, and the reset that worked; again after the teardown, since
            // the driver leaves the changed voltage alone.
            let mut changed = VOLTAGE_AT_REST.to_vec();
            changed[3] += 1;
            changed.push(0);
            let notes = card.note_values(note::VOLTAGE_CHANGED);
            assert_eq!(notes, changed.repeat(2), "{fault:?}");
            assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
        });
    }
}

#[test]
fn a_voltage_change_while_the_card_is_in_use_stops_the_pmu() {
    // Seen by the caller's loop, or only by the teardown.
    for looped in [true, false] {
        let mut card = Card::with_firmware(Fault::None);
        with_firmware(&mut card, |card, session, unload, result| {
            assert!(result.is_ok());
            card.writes.clear();
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(card.writes, []);
            card.set(0xd638, 0x3000);
            if looped {
                assert_eq!(check_in_use(card, session), Err(Error::Voltage));
                assert!(!card.pmu_live && session.distrusted());
                assert_eq!(card.note_values(note::VOLTAGE_CHANGED).len(), 12);
                // The region is held and the falcons run until the teardown. No second reset.
                assert!(card.protected());
                assert_eq!(writes_to(card, FECS..GPCCS + 0x1000), 0);
                card.writes.clear();
                assert_eq!(check_in_use(card, session), Ok(()));
                assert_eq!(card.writes, []);
            }
            assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
            assert!(!card.pmu_live && !card.protected());
            assert!(session.distrusted() && !session.still_protected());
            assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
            // Before the release and after it.
            assert_eq!(card.note_values(note::VOLTAGE_CHANGED).len(), 24);
            assert_eq!(card.get(0xd638), 0x3000);
        });
    }
    // The start without the PMU's firmware has nothing to compare.
    let mut card = Card::new();
    with_images(
        &mut card,
        |_| Ok(()),
        |card, session, _, result| {
            assert!(result.is_ok());
            card.writes.clear();
            card.set(0xd638, 0x3000);
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(card.writes, []);
        },
    );
}

#[test]
fn the_firmware_and_its_layout_belong_together() {
    let mut card = Card::new();
    let (ucode, boot) = (early_release(), bootloader());
    let firmware = AcrFirmware::parse(&ucode, &boot).unwrap();
    let unload = Unload {
        image: &[],
        firmware: &firmware,
    };
    let images = Images {
        region: &[],
        tables: &[],
        load: &[],
        load_firmware: &firmware,
        unload,
    };
    let layout = Layout::with_pmu_firmware(VRAM).unwrap();
    let mut session = Session::default();
    let result = start(&mut card, &mut session, layout, &images, None, |_| Ok(()));
    assert_eq!(result, Err(Error::Firmware));
    assert!(card.writes.iter().all(|write| write.0 == WPR_INFO));
    assert!(card.memory.is_empty());
}

#[test]
fn the_boot_vector_is_the_pmu_entry_of_the_image() {
    let mut image = vec![0u8; 0x1000];
    for (index, (falcon, header)) in [(3, 0x100), (2, 0x300), (0, 0x500)].into_iter().enumerate() {
        le::set::u32(&mut image, index * 24, falcon);
        le::set::u32(&mut image, index * 24 + 4, header);
        le::set::u32(&mut image, header as usize + 208, 0x100 * falcon + 7);
    }
    le::set::u32(&mut image, 72, u32::MAX);
    assert_eq!(boot_vector(&image), Some(7));
    le::set::u32(&mut image, 48, u32::MAX);
    assert_eq!(boot_vector(&image), None);
    le::set::u32(&mut image, 48, 0);
    le::set::u32(&mut image, 52, 0xffff_ff80);
    assert_eq!(boot_vector(&image), None);
    assert_eq!(boot_vector(&[]), None);
}

/// Whether the driver's own files start graphics with the same register lists as linux-firmware's.
/// Says only equal or not, and prints no content.
#[test]
#[ignore = "set NV_RS_GP100_FIRMWARE to gp100.fw and NV_RS_GP100_LINUX_FIRMWARE to nvidia/gp100"]
fn the_580_records_fit_the_start() {
    use crate::gpu::{
        firmware_pack::Pack,
        firmware_unpack::{self, Workspace},
        gp100_gr_init::sw_nonctx_ok,
        gr_netlist::{self, Netlist},
        wpr_blob::{self, Composed, Gp100Inputs},
    };
    use std::{boxed::Box, env::var_os, fs::read, path::PathBuf};
    let bytes = read(var_os("NV_RS_GP100_FIRMWARE").unwrap()).unwrap();
    let directory = PathBuf::from(var_os("NV_RS_GP100_LINUX_FIRMWARE").unwrap());
    let file = |name: &str| read(directory.join(name)).unwrap();
    let pack = Pack::parse(&bytes).unwrap();
    let mut workspace = Box::new(Workspace::new());
    let mut decode = |descriptor| {
        let record = pack.descriptor(descriptor).unwrap();
        let mut output = vec![0; record.header.decoded_size as usize];
        let limits = firmware_unpack::Limits {
            max_output: output.len(),
            max_blocks: 4096,
            max_symbols: 1 << 24,
        };
        firmware_unpack::unpack(
            record.header,
            record.stored,
            &mut output,
            &mut workspace,
            limits,
        )
        .unwrap();
        output
    };

    // The ACR: the version-1 descriptor and the signature fit its data.
    let acr = [
        0x114_fb60, 0x114_fb78, 0x114_fc50, 0x114_fc68, 0x114_fc80, 0x114_fc98,
    ]
    .map(&mut decode);
    let sizes = [0x3000, 0x24, 0x10, 0x10, 4, 4];
    assert_eq!(acr.each_ref().map(|record| record.len()), sizes);
    let boot = file("acr/bl.bin");
    let [image, layout, production, debug, patch_location, signature_index] = &acr;
    let records = super::super::gp100_acr::LoadRecords {
        image,
        layout,
        production,
        debug,
        patch_location,
        signature_index,
    };
    let firmware = AcrFirmware::from_records(&records, &boot).unwrap();
    let place = Layout::with_pmu_firmware(VRAM).unwrap();
    let mut load = vec![0; firmware.image_size()];
    let (shadow, wpr) = (place.shadow().unwrap(), place.wpr());
    firmware
        .load_image_with_shadow(shadow, wpr, place.region_bytes(), false, &mut load)
        .unwrap();
    assert!(load.len() <= CODE_BYTES);

    // The region image names the PMU's entry. HWCFG is a Tesla P100's.
    let inputs = Gp100Inputs {
        region_base: wpr,
        pmu_debug_word: 0,
        pmu_hwcfg: 0x400d_40c0,
    };
    let mut region = vec![0; place.region_bytes() as usize];
    let mut scratch = vec![0; wpr_blob::gp100_scratch_bytes(&pack).unwrap()];
    let mut composed = Composed::EMPTY;
    wpr_blob::compose_gp100_into(
        &pack,
        &inputs,
        &mut Workspace::new(),
        &mut scratch,
        &mut region,
        &mut composed,
    )
    .unwrap();
    assert_eq!(composed.count, 3);
    assert!(boot_vector(&region).is_some_and(|vector| vector < 0xc000));

    let netlist = decode(wpr_blob::GP100_NETLIST);
    let limits = gr_netlist::Limits {
        max_bytes: netlist.len(),
        max_regions: 4096,
    };
    let netlist = Netlist::parse(&netlist, limits).unwrap();
    assert!(sw_nonctx_ok(netlist.get(6).unwrap().bytes));
    for (id, name) in [
        (4, "gr/sw_bundle_init.bin"),
        (5, "gr/sw_ctx.bin"),
        (6, "gr/sw_nonctx.bin"),
        (7, "gr/sw_method_init.bin"),
    ] {
        let list = netlist.get(id).unwrap().bytes;
        let equal = list == file(name);
        std::println!("region {id} equals {name}: {equal}");
    }
}
