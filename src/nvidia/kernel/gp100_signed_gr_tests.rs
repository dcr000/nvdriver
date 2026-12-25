use super::*;
use core::{cell::Cell, ptr};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    firmware_pack::{MAGIC, VERSION},
    legacy_hal::chip::ChipId,
    registers::RegisterIo,
    stage::GPU_IS_LOST,
};
use std::collections::HashMap;

unsafe extern "C" {
    fn fixture_firmware_file_set(slot: u32, name: *const u8, data: *const u8, size: usize);
    safe fn fixture_firmware_held() -> u32;
    safe fn fixture_gp100_signed_gr_set(on: bool);
    safe fn fixture_legacy_fw_log_take() -> *const core::ffi::c_char;
}

std::thread_local! {
    /// [`start`] gives [`running`] instead of a real start.
    static START_WORKS: Cell<bool> = const { Cell::new(false) };
    /// The calls of [`retire`].
    static RETIRED: Cell<u32> = const { Cell::new(0) };
}

pub(super) fn start_works() -> bool {
    START_WORKS.get()
}

pub(super) fn retired() {
    RETIRED.set(RETIRED.get() + 1);
}

/// `test` with a start that works, and how often the region was released.
pub(crate) fn with_working_start<T>(test: impl FnOnce() -> T) -> (T, u32) {
    RETIRED.set(0);
    START_WORKS.set(true);
    let result = test();
    START_WORKS.set(false);
    (result, RETIRED.get())
}

/// What [`start`] returns, without anything behind it on the card.
pub(super) fn running(firmware: Firmware) -> SignedGr {
    let mut graphics = Graphics::new().unwrap();
    graphics.get().sizes.main = 0xb_0f00;
    SignedGr {
        ctx_size: 0xb_0f00,
        graphics,
        firmware,
        unload_image: HeapBuf::alloc(4).unwrap(),
        session: on_heap().unwrap(),
        transport: on_heap().unwrap(),
    }
}

fn forget_stops() {
    for slot in &STOPS.0 {
        slot.store(0, Ordering::Release);
    }
}

/// `run` while the card of `pci` is stopped.
pub(crate) fn with_test_stop<T>(pci: *mut c_void, run: impl FnOnce() -> T) -> T {
    STOPS.add(card(pci), Stop::Firmware);
    let result = run();
    forget_stops();
    result
}

/// The log lines of this module since the last call.
pub(crate) fn log_lines() -> String {
    // SAFETY: a string that stays as it is until the next call.
    let lines = unsafe { CStr::from_ptr(fixture_legacy_fw_log_take()) };
    lines.to_str().unwrap().into()
}

/// The firmware files of one test, under the names the driver asks for. The contents are made up;
/// only the structure is that of the real files.
pub(crate) struct Files {
    pack: Vec<u8>,
    bootloader: Vec<u8>,
    unload: Vec<u8>,
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// A container with these records, stored as they are.
fn pack(records: &[(u32, Vec<u8>)]) -> Vec<u8> {
    let count = records.len();
    let mut bytes = MAGIC.to_vec();
    bytes.extend(words(&[VERSION, count as u32]));
    bytes.extend([0; 32]);
    let mut at = (48 + 64 * count) as u32;
    for (descriptor, stored) in records {
        let size = stored.len() as u32;
        bytes.extend(words(&[*descriptor, 0, 0, size, size, 0, at, 0]));
        bytes.extend([0; 32]);
        at += size;
    }
    records.iter().for_each(|(_, stored)| bytes.extend(stored));
    bytes
}

/// `struct nvfw_hs_load_header`: code, data and one app of an image of 0x600 bytes or more.
const LOAD_HEADER: [u32; 9] = [0, 0x100, 0x200, 0x400, 1, 0x100, 0x100, 0, 0];

/// Every record a start needs. `register` is the only one of PGRAPH's register list.
fn records(register: u32) -> Vec<(u32, Vec<u8>)> {
    // The three images of the region with their layouts and signatures.
    let region = [
        0x114_92f0, 0x114_93f8, 0x114_86c0, 0x114_a478, 0x114_a568, 0x114_9878, 0x114_f6c8,
        0x114_f6b0, 0x114_b108,
    ];
    let mut records: Vec<_> = region.map(|descriptor| (descriptor, vec![0; 4])).into();
    let netlist = words(&[0, 1, REGION_NONCTX, 8, 20, register, 0]);
    records.push((wpr_blob::GP100_NETLIST, netlist));
    for (descriptor, size) in ACR_RECORDS {
        records.push((descriptor, vec![0; size]));
    }
    let mut set = |descriptor, bytes| {
        let record = records.iter_mut().find(|record| record.0 == descriptor);
        record.unwrap().1 = bytes;
    };
    set(ACR_RECORDS[1].0, words(&LOAD_HEADER));
    set(ACR_RECORDS[4].0, words(&[0x200]));
    records
}

/// `struct nvfw_bin_hdr`, then the header, then the image.
fn container(header: &[u32], image: usize) -> Vec<u8> {
    let image_at = 24 + 4 * header.len();
    let total = image_at + image;
    let mut bytes = words(&[0x10de, 1, total as u32, 24, image_at as u32, image as u32]);
    bytes.extend(words(header));
    bytes.resize(total, 0);
    bytes
}

const REGISTER: u32 = 0x40_4154;

impl Files {
    pub(crate) fn good() -> Self {
        // `struct nvfw_hs_header`: the debug and the production signature, the file offsets of the
        // patch location and of the signature index, the load header; then what they name.
        let mut unload = vec![56, 16, 72, 16, 88, 92, 96, 36];
        unload.extend([0; 8]);
        unload.extend([0x200, 0]);
        unload.extend(LOAD_HEADER);
        Self {
            pack: pack(&records(REGISTER)),
            bootloader: container(&[0xfd, 0, 0, 0x100, 0, 0], 0x100),
            unload: container(&unload, 0x600),
        }
    }

    pub(crate) fn without_unload_image() -> Self {
        Self { unload: Vec::new(), ..Self::good() }
    }

    /// Runs `test` with these files installed, an empty one missing, and with the parameter on.
    pub(crate) fn installed<T>(&self, test: impl FnOnce() -> T) -> T {
        let names = [
            c"nvidia-rs/580.178.04/gp100.fw",
            ACR_BOOTLOADER,
            ACR_UNLOAD,
        ];
        let files = [&self.pack, &self.bootloader, &self.unload];
        for (slot, (name, file)) in (0..).zip(names.into_iter().zip(files)) {
            let data = if file.is_empty() { ptr::null() } else { file.as_ptr() };
            // SAFETY: name and file outlive the test, which takes them out again.
            unsafe { fixture_firmware_file_set(slot, name.as_ptr().cast(), data, file.len()) };
        }
        let held = fixture_firmware_held();
        fixture_gp100_signed_gr_set(true);
        let result = test();
        fixture_gp100_signed_gr_set(false);
        for slot in 0..3 {
            // SAFETY: takes the file out.
            unsafe { fixture_firmware_file_set(slot, ptr::null(), ptr::null(), 0) };
        }
        assert_eq!(fixture_firmware_held(), held, "a file was not released");
        result
    }

    /// What [`collect`] makes of the installed files.
    fn collected() -> Result<Firmware, Failed> {
        let pci = ptr::null_mut();
        // SAFETY: the stubs of the loader, the notes and the log take any token.
        unsafe {
            let pack = LoadedPack::request_legacy(pci, ChipId::Gp100);
            collect(pci, pack.as_ref().ok())
        }
    }

    /// [`running`] with these files while `test` runs, which has to release them.
    pub(crate) fn with_running<T>(&self, test: impl FnOnce(SignedGr) -> T) -> T {
        self.installed(|| test(running(Self::collected().ok().unwrap())))
    }

    /// What [`collect`] says about them.
    fn failure(&self) -> Option<(Prepare, i32)> {
        self.installed(|| Self::collected().err())
    }

    fn with_records(change: impl FnOnce(&mut Vec<(u32, Vec<u8>)>)) -> Self {
        let mut records = records(REGISTER);
        change(&mut records);
        Self { pack: pack(&records), ..Self::good() }
    }

    fn with_record(descriptor: u32, bytes: Vec<u8>) -> Self {
        Self::with_records(|records| {
            let record = records.iter_mut().find(|record| record.0 == descriptor);
            record.unwrap().1 = bytes;
        })
    }

    fn without_record(descriptor: u32) -> Self {
        Self::with_records(|records| records.retain(|record| record.0 != descriptor))
    }
}

#[test]
fn a_complete_set_of_files_is_accepted() {
    assert_eq!(Files::good().failure(), None);
}

#[test]
fn a_missing_file_is_named() {
    let good = Files::good;
    for (files, step) in [
        (Files { pack: Vec::new(), ..good() }, Prepare::Pack),
        (Files { bootloader: Vec::new(), ..good() }, Prepare::BootloaderFile),
        (Files::without_unload_image(), Prepare::UnloadFile),
    ] {
        assert_eq!(files.failure(), Some((step, -2)));
    }
}

#[test]
fn a_file_of_another_version_or_a_damaged_one_is_refused() {
    let good = Files::good;
    let cut = |mut file: Vec<u8>| {
        file.truncate(file.len() - 4);
        file
    };
    let gpccs_image = 0x114_a478;
    for (files, failed) in [
        // An older extractor wrote no graphics records.
        (Files::without_record(gpccs_image), (Prepare::Pack, -22)),
        (Files::without_record(ACR_RECORDS[0].0), (Prepare::AcrRecords, -2)),
        (
            Files::with_record(ACR_RECORDS[0].0, vec![0; 0x2f00]),
            (Prepare::AcrRecords, -22),
        ),
        // More than one app.
        (
            Files::with_record(ACR_RECORDS[1].0, words(&[0, 0x100, 0x200, 0x400, 2, 0x100, 0x100, 0, 0])),
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files::with_record(wpr_blob::GP100_NETLIST, vec![0; NETLIST_BYTES + 4]),
            (Prepare::Netlist, -22),
        ),
        // No register list, and one that names a register of the PMU.
        (
            Files::with_record(wpr_blob::GP100_NETLIST, words(&[0, 0])),
            (Prepare::NonContextList, -22),
        ),
        (
            Files { pack: pack(&records(0x10_a100)), ..good() },
            (Prepare::NonContextList, -22),
        ),
        (
            Files { bootloader: cut(good().bootloader), ..good() },
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files { unload: cut(good().unload), ..good() },
            (Prepare::UnloadFirmware, -22),
        ),
    ] {
        assert_eq!(files.failure(), Some(failed));
    }
}

/// The golden context gets the register lists of the netlist, each under its own number.
#[test]
fn the_golden_context_gets_the_lists_of_the_netlist() {
    let lists = [
        (REGION_BUNDLE_INIT, [1, 2]),
        (REGION_CTX, [3, 4]),
        (REGION_NONCTX, [REGISTER, 0]),
        (REGION_METHOD_INIT, [5, 6]),
    ];
    // The version and the count, then number, bytes and offset of each list, then the lists.
    let mut netlist = vec![0, lists.len() as u32];
    for (index, (id, _)) in (0..).zip(&lists) {
        netlist.extend([*id, 8, 8 + 12 * lists.len() as u32 + 8 * index]);
    }
    lists.iter().for_each(|(_, list)| netlist.extend(list));
    let files = Files::with_record(wpr_blob::GP100_NETLIST, words(&netlist));
    files.with_running(|gr| {
        let regions = gr.golden_regions();
        assert_eq!(regions.sw_bundle_init, words(&[1, 2]));
        assert_eq!(regions.sw_ctx_load, words(&[3, 4]));
        assert_eq!(regions.sw_method_init, words(&[5, 6]));
    });
}

#[test]
fn only_the_board_that_ran_it_starts_with_it() {
    let boards = [0x15f7, 0x15f8, 0x15f9].map(|device| board_tested(ptr::null_mut(), device));
    assert_eq!(boards, [false, true, false]);
}

/// A card's PROM whose InfoROM has one retired page: `with_ecc` and `without`, as addresses.
fn prom(with_ecc: u64, without: u64) -> Vec<u8> {
    const BLOCK: usize = 0x80;
    // `INFOROM_PBL_OBJECT_V2_01`: the header, the page size, the count, the limit, two lists of 20.
    let mut list = b"PBL\x02\x01\x50\x01\x00\x04\x01\x14".to_vec();
    list.resize(0x150, 0);
    list[11..19].copy_from_slice(&(with_ecc >> 12).to_le_bytes());
    list[171..179].copy_from_slice(&(without >> 12).to_le_bytes());
    let mut prom = b"JFFS\x02\0\0\0\x00\x02\0\0".to_vec();
    prom.resize(BLOCK, 0);
    for (index, payload) in list.chunks(112).enumerate() {
        let mut block = vec![6, b'P', b'B', b'L', (index * 112) as u8, 0, payload.len() as u8, 0];
        block.resize(16, 0);
        block.extend(payload);
        block[8] = block.iter().fold(0u8, |sum, byte| sum.wrapping_sub(*byte));
        prom.extend(block);
    }
    prom
}

#[test]
fn a_retired_page_in_the_region_or_an_unreadable_list_refuses_the_start() {
    const GIB: u64 = 1 << 30;
    let place = |vram_bytes, prom: Vec<u8>| {
        let read = |address: u64| {
            let at = address.checked_sub(gp100_inforom::PROM_BASE)? as usize;
            let word = prom.get(at..at + 4)?;
            Some(u32::from_le_bytes(word.try_into().unwrap()))
        };
        super::place(vram_bytes, read).map(Layout::wpr)
    };
    let wpr = Layout::new(16 * GIB, &[]).unwrap().wpr();
    let elsewhere = 5 << 12;
    let refused = |error| Err((Prepare::RetiredPages, error));
    for (with_ecc, without, expected) in [
        (elsewhere, elsewhere, Ok(wpr)),
        (wpr, elsewhere, refused(-28)),
        (elsewhere, wpr + 0x1000, refused(-28)),
    ] {
        assert_eq!(place(16 * GIB, prom(with_ecc, without)), expected);
    }
    // A checksum that does not fit, a read that fails, and no file system at all.
    let mut damaged = prom(elsewhere, elsewhere);
    damaged[0x80 + 100] ^= 1;
    let mut cut = prom(elsewhere, elsewhere);
    cut.truncate(0x180);
    for prom in [damaged, cut, vec![0; 0x10_0000]] {
        assert_eq!(place(16 * GIB, prom), refused(-5));
    }
    // What `vram_limit_mb=512` leaves has no place for it, whatever the list says.
    let small = place(GIB / 2, prom(elsewhere, elsewhere));
    assert_eq!(small, Err((Prepare::VideoMemory, -28)));
}

#[test]
fn only_a_changed_voltage_stops_the_other_cards() {
    const CARDS: [u32; 3] = [0x0200, 0x0300, 0x1_0200];
    let stops = Stops::new();
    let reasons = || CARDS.map(|card| stops.reason(card));
    assert_eq!(reasons(), [0; 3]);
    stops.add(CARDS[0], Stop::Unreadable);
    // The first reason of a card stays.
    stops.add(CARDS[0], Stop::Firmware);
    assert_eq!(reasons(), [3, 0, 0]);
    stops.add(CARDS[1], Stop::Firmware);
    assert_eq!(reasons(), [3, 2, 0]);
    stops.add(CARDS[1], Stop::Voltage);
    assert_eq!(reasons()[2], 1);
}

#[test]
fn a_full_list_of_stopped_cards_stops_every_card() {
    let stops = Stops::new();
    for card in 1..=MAX_GPUS as u32 {
        stops.add(card, Stop::Unreadable);
    }
    assert_eq!((stops.reason(1), stops.reason(0x5000)), (3, 0));
    stops.add(0x4000, Stop::Firmware);
    assert_eq!((stops.reason(1), stops.reason(0x5000)), (2, 2));
}

const PMC_ENABLE: u32 = 0x200;
/// With the PMU off.
const PMC: u32 = 0x4c00_002d;

/// A card that is only memory: no region is protected, and its PMU binds no instance block.
struct Plain {
    /// By the base of the PRAMIN window, for registers outside it 0, and the register.
    words: HashMap<(u32, u32), u32>,
    /// The writes of `NV_PMC_ENABLE` that work, and how many fail after them.
    pmc_writes: u32,
    refused: u32,
    clock: u64,
}

impl Plain {
    fn new(refused: u32) -> Self {
        // One engine, graphics, with reset bit 12 on runlist 0.
        let words = [(PMC_ENABLE, PMC), (0x2_2700, 0x8000_1816), (0x2_2704, 3)];
        // Three resets of the PMU come before `start` puts the register back.
        let words = words.map(|(at, word)| ((0, at), word)).into();
        Self { words, pmc_writes: 6, refused, clock: 0 }
    }

    fn key(&self, register: u32) -> (u32, u32) {
        let pramin = (0x70_0000..0x80_0000).contains(&register);
        let base = self.words.get(&(0, 0x1700)).filter(|_| pramin);
        (base.map_or(0, |base| base + 1), register)
    }
}

impl RegisterIo for Plain {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        Ok(self.words.get(&self.key(register)).copied().unwrap_or(0))
    }
    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        if register == PMC_ENABLE {
            if self.pmc_writes == 0 && self.refused > 0 {
                self.refused -= 1;
                return Err(GPU_IS_LOST);
            }
            self.pmc_writes = self.pmc_writes.saturating_sub(1);
        }
        self.words.insert(self.key(register), value);
        Ok(())
    }
}

impl Host for Plain {
    fn delay_us(&mut self, microseconds: u32) {
        self.clock += u64::from(microseconds) * 1000;
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.clock
    }
    fn tick(&mut self) {
        self.clock += 4_000_000;
    }
    fn note(&mut self, _: u32, _: u32) {}
}

/// [`finish`] after a start that failed on a [`Plain`] card, and what the log and the later opens say.
fn finish_a_failed_start(firmware: &Firmware, refused: u32, reason: u32) {
    let (region, tables) = (vec![0; REGION_BYTES as usize], vec![0; TABLE_BYTES]);
    let (load, unload) = (firmware.load_acr().ok().unwrap(), firmware.unload_acr().ok().unwrap());
    let (load_bytes, unload_bytes) = (vec![0; load.image_size()], vec![0; unload.image_size()]);
    let images = Images {
        region: &region,
        tables: &tables,
        load: AcrImage { bytes: &load_bytes, firmware: &load },
        unload: AcrImage { bytes: &unload_bytes, firmware: &unload },
    };
    let layout = Layout::new(16 << 30, &[]).unwrap();
    let (mut card, mut session) = (Plain::new(refused), Session::default());
    let pmu = PmuFirmware { boot_vector: 0, transport: &mut Transport::default() };
    let started = secure_boot::start(&mut card, &mut session, layout, &images, pmu, |_| Ok(()));
    assert!(started.is_err() && !session.still_protected());
    assert_eq!(session.needs_stop(), refused > 0);

    let pci = ptr::null_mut();
    if session.needs_stop() {
        // So does the session of a card that runs, and a recovery that worked refuses nothing.
        for (result, refuses) in [(Ok(()), false), (Err(Error::Fault), true)] {
            assert_eq!(recovered(pci, &session, result), result.map_err(Error::errno));
            // SAFETY: the stub of the PCI address takes any token.
            assert_eq!(unsafe { nv_rs_gp100_stop_reason(pci) } != 0, refuses);
        }
        forget_stops();
    }
    log_lines();
    REGIONS.set(super::card(pci), true);
    finish(pci, &mut card, &mut session);
    // SAFETY: the stub of the PCI address takes any token.
    assert!(!unsafe { nv_rs_gp100_region_held(pci) });
    assert_eq!(session.needs_stop(), reason != 0);
    assert_eq!(card.words[&(0, PMC_ENABLE)] == PMC, reason == 0);
    // SAFETY: the stub of the PCI address takes any token.
    assert_eq!(unsafe { nv_rs_gp100_stop_reason(pci) }, reason);
    let log = log_lines();
    assert_eq!(log.contains("NOT PUT BACK") && log.contains("STOPPED"), reason != 0);
    assert!(!log.contains("STILL PROTECTED"));
    forget_stops();
}

#[test]
fn a_register_that_was_not_put_back_gets_one_more_try_and_then_stops_the_card() {
    Files::good().installed(|| {
        let firmware = Files::collected().ok().unwrap();
        for (refused, reason) in [(0, 0), (1, 0), (u32::MAX, Stop::Restore as u32)] {
            finish_a_failed_start(&firmware, refused, reason);
        }
    });
}

#[test]
fn a_region_is_held_until_its_own_card_releases_it() {
    // Card 0 is a valid place in the machine.
    const CARDS: [u32; 3] = [0, 0x0300, 0x1_0300];
    let regions = Regions::new();
    let held = || CARDS.map(|card| regions.held(card));
    assert_eq!(held(), [false; 3]);
    regions.set(CARDS[0], true);
    regions.set(CARDS[1], true);
    regions.set(CARDS[1], true);
    assert_eq!(held(), [true, true, false]);
    regions.set(CARDS[2], false);
    regions.set(CARDS[1], false);
    assert_eq!(held(), [true, false, false]);
    // Its slot is free again.
    for card in 1..MAX_GPUS as u32 {
        regions.set(card, true);
    }
    assert!((0..MAX_GPUS as u32).all(|card| regions.held(card)));
    // One card too many is not taken for another.
    regions.set(0x5000, true);
    assert!(!regions.held(0x5000) && regions.held(CARDS[0]));
}
