//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] runs `nv_rs_core::gpu::gp100_secure_boot`: the high-secure ACR on the PMU protects a
//! region of video memory that holds the firmware of FECS, GPCCS and the PMU, and the PMU's loads the
//! other two out of it.
//! [`retire`] releases that region again, without which no other driver can start the card.
//!
//! The firmware is that of driver 580.178.04 in `gp100.fw` ([`Records`]). Two files come from
//! linux-firmware's `nvidia/gp100`: the ACR's bootloader and its unload image ([`FILES`]).
use crate::{
    devinit_bringup::HeapBuf,
    firmware_pack::{request_cstr, FirmwareFile, LoadedPack},
    ga10x_gsp::Heap,
    gpu::{GpuLease, LockedGpuRegisters},
    gpu_registry::MAX_GPUS,
    pmu_bringup::RegsGoldenIo,
};
use core::{
    ffi::{c_void, CStr},
    mem::MaybeUninit,
    sync::atomic::{AtomicU64, Ordering},
};
use nv_rs_core::gpu::{
    firmware_pack::Pack,
    firmware_unpack::{self, Workspace},
    gp100_acr::{AcrFirmware, LoadRecords},
    gp100_gr_init::{self, Topology},
    gp100_secure_boot::{
        self as secure_boot,
        firmware::{boot_vector, PmuFirmware},
        graphics::ContextSizes,
        memory::{AcrImage, Images, Layout, REGION_BYTES, TABLE_BYTES},
        pmu::debug_mode,
        Error, Host, Session,
    },
    gr_golden::GoldenRegions,
    gr_netlist::{self, Netlist},
    pmu_fbq::Transport,
    registers::RegisterIo,
    wpr_blob::{self, Composed, Gp100Inputs, Placed},
};

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
    fn nv_rs_gp100_check_stopped(pci: *mut c_void) -> i32;
    fn nv_rs_pci_bdf(
        pci: *mut c_void,
        domain: *mut u16,
        bus: *mut u8,
        device: *mut u8,
        function: *mut u8,
    ) -> bool;
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_legacy_fw_log(pci: *mut c_void, what: *const u8, err: i32);
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_os_schedule_tick();
}

/// What failed before the first register write, a [`Prepare`] value or `0x100` plus the index of a
/// missing file in [`FILES`], then the errno.
const NOTE_PREPARE_STEP: u32 = 0x4c47_0301;
const NOTE_PREPARE_ERROR: u32 = 0x4c47_0302;
const NOTE_MISSING_FILE: u32 = 0x100;

#[derive(Clone, Copy)]
#[repr(u32)]
enum Prepare {
    NonContextList = 7,
    RegionImage = 8,
    LoadFirmware = 9,
    LoadImage = 10,
    UnloadFirmware = 11,
    PageTables = 12,
    DebugFuse = 13,
    VideoMemory = 14,
    /// `gp100.fw` is missing or damaged, or an older one without the graphics records.
    Pack = 15,
    AcrRecords = 16,
    Netlist = 17,
    PmuFirmware = 18,
}

const ACR_BL: usize = 0;
const ACR_UNLOAD: usize = 1;
const FILES: [&CStr; 2] = [
    c"nvidia/gp100/acr/bl.bin",
    // Releases the region: stock divergence SD-250.
    c"nvidia/gp100/acr/ucode_unload.bin",
];

/// The ACR's load image in `gp100.fw`: descriptor and size of the image, its layout, the production
/// and the debug signature, the patch location and the signature index.
const ACR_RECORDS: [(u32, usize); 6] = [
    (0x114_fb60, 0x3000),
    (0x114_fb78, 0x24),
    (0x114_fc50, 0x10),
    (0x114_fc68, 0x10),
    (0x114_fc80, 4),
    (0x114_fc98, 4),
];
const ACR_BYTES: usize = 0x304c;
/// Room for the decoded netlist.
const NETLIST_BYTES: usize = 0x2_0000;
const PMU_HWCFG: u32 = 0x10_a108;

/// The records of `gp100.fw` that are used decoded.
struct Records {
    /// [`ACR_RECORDS`] one after the other.
    acr: HeapBuf,
    netlist: HeapBuf,
}

impl Records {
    #[inline(never)]
    fn decode(pack: &Pack<'_>) -> Result<Self, (Prepare, i32)> {
        // SAFETY: all-zero is a valid `Workspace`, which says so itself.
        let workspace = unsafe { Heap::<Workspace>::zeroed() };
        let mut workspace = workspace.ok_or((Prepare::AcrRecords, -12))?;
        let mut acr = HeapBuf::alloc(ACR_BYTES).ok_or((Prepare::AcrRecords, -12))?;
        let mut rest = acr.as_mut_slice();
        for &(descriptor, size) in &ACR_RECORDS {
            let (output, tail) = rest
                .split_at_mut_checked(size)
                .ok_or((Prepare::AcrRecords, -22))?;
            decode(pack, descriptor, output, workspace.get())
                .map_err(|error| (Prepare::AcrRecords, error))?;
            rest = tail;
        }
        let record = pack.descriptor(wpr_blob::GP100_NETLIST);
        let size = record.map_or(0, |record| record.header.decoded_size as usize);
        if size == 0 || size > NETLIST_BYTES {
            return Err((Prepare::Netlist, -22));
        }
        let mut netlist = HeapBuf::alloc(size).ok_or((Prepare::Netlist, -12))?;
        let output = netlist.as_mut_slice();
        decode(pack, wpr_blob::GP100_NETLIST, output, workspace.get())
            .map_err(|error| (Prepare::Netlist, error))?;
        Ok(Self { acr, netlist })
    }

    fn acr(&self) -> LoadRecords<'_> {
        let mut rest = self.acr.as_slice();
        let mut next = |index: usize| {
            let (record, tail) = rest.split_at(ACR_RECORDS[index].1);
            rest = tail;
            record
        };
        LoadRecords {
            image: next(0),
            layout: next(1),
            production: next(2),
            debug: next(3),
            patch_location: next(4),
            signature_index: next(5),
        }
    }

    /// One of the netlist's register lists; empty when it is not there.
    fn list(&self, id: u32) -> &[u8] {
        let bytes = self.netlist.as_slice();
        let limits = gr_netlist::Limits {
            max_bytes: bytes.len(),
            max_regions: 4096,
        };
        let netlist = Netlist::parse(bytes, limits).ok();
        let region = netlist.and_then(|netlist| netlist.get(id));
        region.map_or(&[], |region| region.bytes)
    }
}

/// Decodes a record of exactly the size of `output`.
#[inline(never)]
fn decode(
    pack: &Pack<'_>,
    descriptor: u32,
    output: &mut [u8],
    workspace: &mut Workspace,
) -> Result<(), i32> {
    let record = pack.descriptor(descriptor).ok_or(-2)?;
    let size = output.len();
    if record.header.decoded_size as usize != size {
        return Err(-22);
    }
    let limits = firmware_unpack::Limits {
        max_output: size,
        max_blocks: 4096,
        max_symbols: 1 << 24,
    };
    match firmware_unpack::unpack(record.header, record.stored, output, workspace, limits) {
        Ok(decoded) if decoded.bytes() == size => Ok(()),
        _ => Err(-22),
    }
}

/// Netlist regions: `sw_bundle_init`, `sw_ctx_load`, `sw_non_ctx_load` and `sw_method_init`.
const REGION_BUNDLE_INIT: u32 = 4;
const REGION_CTX: u32 = 5;
const REGION_NONCTX: u32 = 6;
const REGION_METHOD_INIT: u32 = 7;

impl Host for LockedGpuRegisters {
    fn delay_us(&mut self, microseconds: u32) {
        // SAFETY: a bounded busy wait without arguments that could be invalid.
        unsafe { nv_rs_os_busy_us(microseconds) };
    }
    fn monotonic_ns(&mut self) -> u64 {
        crate::clock::LinuxClock.monotonic_ns()
    }
    fn tick(&mut self) {
        // SAFETY: the register lock is a mutex taken in process context, so its holder may sleep.
        unsafe { nv_rs_os_schedule_tick() };
    }
    fn note(&mut self, code: u32, value: u32) {
        // SAFETY: the token of the PCI function whose registers this guard holds locked.
        unsafe { nv_rs_bringup_note(self.pci_token(), code, value) };
    }
}

/// Whether the module parameter `gp100_signed_gr` is on.
pub(super) fn enabled() -> bool {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    unsafe { nv_rs_gp100_signed_gr() }
}

/// Whether the start may run on the board with PCI device id `device`: only the Tesla P100 PCIe 16 GB
/// has run it. The 12 GB and SXM2 boards have the same chip. On any other board it says so in the log,
/// and the caller takes the path of the parameter's value 0.
pub(super) fn board_tested(pci: *mut c_void, device: u16) -> bool {
    let tested = device == 0x15f8;
    if !tested {
        let what = c"gp100_signed_gr: not tested on this board, starting without it";
        log(pci, what, -95);
    }
    tested
}

/// The firmware of one start. Holding it needs no register access.
pub(super) struct Firmware {
    state: Heap<State>,
    records: Records,
}

/// FECS and GPCCS run, their context sizes are read, and the region is held until [`retire`].
#[must_use = "the region stays protected until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    unload_image: HeapBuf,
    state: Heap<State>,
    records: Records,
}

/// All-zero is "no file, nothing touched".
struct State {
    files: [FirmwareFile; FILES.len()],
    session: Session,
    topology: Topology,
    sizes: ContextSizes,
}

impl SignedGr {
    /// The active GPCs, TPCs, PPCs and ROP units, read from the live registers.
    pub(super) fn topology(&self) -> &Topology {
        &self.state.as_ref().topology
    }

    /// The input of `gr_golden::gp100`: the geometry with `sw_ctx`, `sw_bundle_init` and
    /// `sw_method_init`.
    pub(super) fn golden_regions(&self) -> GoldenRegions<'_> {
        let mut regions = self.topology().regions();
        regions.sw_ctx_load = self.records.list(REGION_CTX);
        regions.sw_bundle_init = self.records.list(REGION_BUNDLE_INIT);
        regions.sw_method_init = self.records.list(REGION_METHOD_INIT);
        regions
    }
}

fn note_failure(pci: *mut c_void, step: u32, error: i32) -> i32 {
    // SAFETY: the callers pass the token of the adapter they hold.
    unsafe {
        nv_rs_bringup_note(pci, NOTE_PREPARE_STEP, step);
        nv_rs_bringup_note(pci, NOTE_PREPARE_ERROR, error as u32);
    }
    error
}

fn log(pci: *mut c_void, what: &CStr, error: i32) {
    // SAFETY: a NUL-terminated string and the token of the adapter the caller holds.
    unsafe { nv_rs_legacy_fw_log(pci, what.as_ptr().cast(), error) };
}

/// The region outlives the driver when its unload fails. Also what a shutdown knows of it.
fn note_region(pci: *mut c_void, session: &Session) {
    let held = session.still_protected();
    REGIONS.set(card(pci), held);
    if held {
        log_protected(pci);
    }
}

fn log_protected(pci: *mut c_void) {
    let what = c"gp100_signed_gr: a video memory region is STILL PROTECTED; cut the machine's power before NVIDIA's driver is loaded";
    log(pci, what, Error::Protected.errno());
}

/// The registers were refused, so [`retire`] could not run and the region stays protected.
pub(super) fn not_released(pci: *mut c_void, error: i32) {
    let what = c"gp100_signed_gr: no access to the registers, the region was not released";
    log(pci, what, error);
    log_protected(pci);
}

/// The cards whose region the signed firmware may hold: a start began, or found one protected, and
/// no release has worked since. 0, or a card with [`Regions::HELD`].
struct Regions([AtomicU64; MAX_GPUS]);

static REGIONS: Regions = Regions::new();

impl Regions {
    const HELD: u64 = 1 << 32;

    const fn new() -> Self {
        Self([const { AtomicU64::new(0) }; MAX_GPUS])
    }

    /// Only the runtime worker of `card` calls this for `card`.
    fn set(&self, card: u32, held: bool) {
        let entry = Self::HELD | u64::from(card);
        if !held {
            for slot in &self.0 {
                let _ = slot.compare_exchange(entry, 0, Ordering::AcqRel, Ordering::Acquire);
            }
        } else if !self.held(card) {
            // There are as many slots as cards. A shutdown waits the usual time for one without.
            let _ = self.0.iter().any(|slot| {
                slot.compare_exchange(0, entry, Ordering::AcqRel, Ordering::Acquire).is_ok()
            });
        }
    }

    fn held(&self, card: u32) -> bool {
        let entry = Self::HELD | u64::from(card);
        self.0.iter().any(|slot| slot.load(Ordering::Acquire) == entry)
    }
}

/// Whether a region of this card's video memory may be protected, so that no other driver can start
/// the card. Without a register access: this is what the driver itself did and read last.
///
/// # Safety
/// `pci` is the token of a live adapter.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gp100_region_held(pci: *mut c_void) -> bool {
    REGIONS.held(card(pci))
}

/// Why the PMU's firmware must not run again before the module is loaded again. `gpu_owner.c` has a
/// text for each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Stop {
    /// A voltage register changed. This stops every GP100: the firmware is the same on all.
    Voltage = 1,
    /// The firmware did not do what was expected of it.
    Firmware = 2,
    /// The voltage registers do not read, so nobody knows whether they changed.
    Unreadable = 3,
}

impl Stop {
    fn of(session: &Session) -> Option<Self> {
        if session.voltage_changed() {
            Some(Self::Voltage)
        } else if session.distrusted() {
            Some(Self::Firmware)
        } else if session.unreadable() {
            Some(Self::Unreadable)
        } else {
            None
        }
    }
}

/// The stops since the module was loaded: 0, or a card and a [`Stop`]. Nothing takes one back.
struct Stops([AtomicU64; MAX_GPUS]);

static STOPS: Stops = Stops::new();

impl Stops {
    /// Stands for every card.
    const EVERY: u32 = u32::MAX;

    const fn new() -> Self {
        Self([const { AtomicU64::new(0) }; MAX_GPUS])
    }

    fn add(&self, card: u32, stop: Stop) {
        let card = if stop == Stop::Voltage { Self::EVERY } else { card };
        let entry = u64::from(card) << 32 | stop as u64;
        for slot in &self.0 {
            match slot.compare_exchange(0, entry, Ordering::AcqRel, Ordering::Acquire) {
                Err(taken) if (taken >> 32) as u32 != card => {}
                _ => return,
            }
        }
        // No slot is left, so every card stops.
        self.0[0].store(u64::from(Self::EVERY) << 32 | stop as u64, Ordering::Release);
    }

    /// 0, or the first [`Stop`] that holds for `card`.
    fn reason(&self, card: u32) -> u32 {
        self.0
            .iter()
            .map(|slot| slot.load(Ordering::Acquire))
            .find(|&stop| stop != 0 && [card, Self::EVERY].contains(&((stop >> 32) as u32)))
            .map_or(0, |stop| stop as u32)
    }
}

/// The card's place in the machine, which stays the same when it is bound again.
fn card(pci: *mut c_void) -> u32 {
    let (mut domain, mut bus, mut device, mut function) = (0u16, 0u8, 0u8, 0u8);
    // SAFETY: the token of an adapter the caller holds, and four locals.
    unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut device, &mut function) };
    u32::from(domain) << 16 | u32::from(bus) << 8 | u32::from(device) << 3 | u32::from(function)
}

/// 0, or why this GP100 is not opened before the module is loaded again: a [`Stop`].
///
/// # Safety
/// `pci` is the token of a live adapter.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gp100_stop_reason(pci: *mut c_void) -> u32 {
    STOPS.reason(card(pci))
}

/// `run` while the card of `pci` is stopped.
#[cfg(test)]
pub(super) fn with_test_stop<T>(pci: *mut c_void, run: impl FnOnce() -> T) -> T {
    STOPS.add(card(pci), Stop::Firmware);
    let result = run();
    for slot in &STOPS.0 {
        slot.store(0, Ordering::Release);
    }
    result
}

/// Refuses every later open when the PMU's firmware must not run again.
fn stop_if_distrusted(pci: *mut c_void, session: &Session) {
    let Some(stop) = Stop::of(session) else {
        return;
    };
    STOPS.add(card(pci), stop);
    let what = if stop == Stop::Voltage {
        c"gp100_signed_gr: STOPPED, every later open of a P100 is refused until the module is loaded again; look at the card first"
    } else {
        c"gp100_signed_gr: STOPPED, every later open of this card is refused until the module is loaded again; look at the card first"
    };
    log(pci, what, -5);
}

/// Requests every firmware file and decodes what is used of `gp100.fw`, which the caller has loaded
/// as `pack`, so that a missing one fails the open before any register write.
/// # Safety
/// `pci` is the live adapter token of the calling owner, which is in sleepable process context
/// without spinlocks held.
#[inline(never)]
pub(super) unsafe fn request(
    pci: *mut c_void,
    pack: Option<&LoadedPack>,
) -> Result<Firmware, i32> {
    let records = decode_pack(pci, pack)?;
    // SAFETY: all-zero is a valid `State`: empty files, integers and false.
    let mut state = unsafe { Heap::<State>::zeroed() }.ok_or(-12)?;
    let files = state.get().files.iter_mut().zip(&FILES).enumerate();
    for (index, (file, name)) in files {
        // SAFETY: the caller's contract; the name is NUL-terminated.
        match unsafe { request_cstr(pci, name.as_ptr().cast()) } {
            Ok(requested) => *file = requested.into(),
            Err(error) => {
                let error = error.errno();
                log(pci, name, error);
                return Err(note_failure(pci, NOTE_MISSING_FILE + index as u32, error));
            }
        }
    }
    Ok(Firmware { state, records })
}

#[inline(never)]
fn decode_pack(pci: *mut c_void, pack: Option<&LoadedPack>) -> Result<Records, i32> {
    let failed = |(step, error): (Prepare, i32)| note_failure(pci, step as u32, error);
    // The caller has logged why there is none.
    let pack = pack.ok_or((Prepare::Pack, -2));
    let pack = pack.and_then(|pack| pack.pack().map_err(|_| (Prepare::Pack, -22)));
    let pack = pack.map_err(failed)?;
    let old = wpr_blob::Error::Unsupported(wpr_blob::Unsupported::Gp100GraphicsRecords);
    if wpr_blob::gp100_scratch_bytes(&pack) == Err(old) {
        // SAFETY: the text is NUL-terminated by its definition; `pci` is the caller's token.
        unsafe { nv_rs_legacy_fw_log(pci, wpr_blob::GP100_OLD_PACK_LOG.as_ptr(), -22) };
        return Err(failed((Prepare::Pack, -22)));
    }
    Records::decode(&pack).map_err(|(step, error)| {
        let what = c"gp100_signed_gr: gp100.fw lacks a usable record of the signed graphics start";
        log(pci, what, error);
        failed((step, error))
    })
}

/// The buffers of one start. The WPR image leaves out the host's copies of the files.
struct Buffers {
    region: HeapBuf,
    tables: HeapBuf,
    load: HeapBuf,
    unload: HeapBuf,
}

/// An empty description. A value of its size must not be moved in the kernel.
#[inline(never)]
fn empty_description() -> Option<Heap<Composed>> {
    // SAFETY: only `Composed` is not all-zero valid, and every field of it is written here.
    unsafe {
        let mut storage = Heap::<MaybeUninit<Composed>>::zeroed()?;
        let composed = storage.get().as_mut_ptr();
        (&raw mut (*composed).total_bytes).write(0);
        (&raw mut (*composed).count).write(0);
        (&raw mut (*composed).request.logical_bytes).write(0);
        (&raw mut (*composed).request.allocation_bytes).write(0);
        (&raw mut (*composed).request.alignment).write(0);
        (&raw mut (*composed).request.attributes).write([0, 0]);
        for index in 0..wpr_blob::MAX_CLIENTS {
            // hygiene-allow: without it the compiler may turn the loop into a call of `memset`.
            let client: Option<Placed> = core::hint::black_box(None);
            (&raw mut (*composed).clients[index]).write(client);
        }
        Heap::from_raw(storage.into_raw().cast())
    }
}

/// The region: GPCCS, FECS and the PMU's firmware.
#[inline(never)]
fn region_image(
    pack: &Pack<'_>,
    layout: Layout,
    debug: bool,
    pmu_hwcfg: u32,
) -> Result<HeapBuf, i32> {
    let inputs = Gp100Inputs {
        region_base: layout.wpr(),
        pmu_debug_word: if debug { 1 << 20 } else { 0 },
        pmu_hwcfg,
    };
    let scratch_bytes = wpr_blob::gp100_scratch_bytes(pack).map_err(|_| -22)?;
    let mut scratch = HeapBuf::alloc(scratch_bytes).ok_or(-12)?;
    let mut region = HeapBuf::alloc(REGION_BYTES as usize).ok_or(-12)?;
    // SAFETY: all-zero is a valid `Workspace`, which says so itself.
    let mut workspace = unsafe { Heap::<Workspace>::zeroed() }.ok_or(-12)?;
    let mut composed = empty_description().ok_or(-12)?;
    wpr_blob::compose_gp100_into(
        pack,
        &inputs,
        workspace.get(),
        scratch.as_mut_slice(),
        region.as_mut_slice(),
        composed.get(),
    )
    .map_err(|_| -22)?;
    let composed = composed.as_ref();
    if composed.count != 3 || composed.total_bytes > REGION_BYTES {
        return Err(-27);
    }
    Ok(region)
}

#[inline(never)]
fn new_transport() -> Option<Heap<MaybeUninit<Transport>>> {
    // SAFETY: `MaybeUninit` takes any bit pattern, and the storage is written in place.
    unsafe {
        let mut storage = Heap::<MaybeUninit<Transport>>::zeroed()?;
        storage.get().as_mut_ptr().write(Transport::default());
        Some(storage)
    }
}

#[inline(never)]
fn prepare(
    region: impl FnOnce() -> Result<HeapBuf, i32>,
    sw_nonctx: &[u8],
    layout: Layout,
    debug: bool,
    load: &AcrFirmware<'_>,
    unload: &AcrFirmware<'_>,
) -> Result<Buffers, (Prepare, i32)> {
    if !gp100_gr_init::sw_nonctx_ok(sw_nonctx) {
        return Err((Prepare::NonContextList, -22));
    }
    let image = |step, bytes, fill: &dyn Fn(&mut [u8]) -> bool| {
        let mut buffer = HeapBuf::alloc(bytes).ok_or((step, -12))?;
        if fill(buffer.as_mut_slice()) {
            Ok(buffer)
        } else {
            Err((step, -22))
        }
    };
    Ok(Buffers {
        region: region().map_err(|error| (Prepare::RegionImage, error))?,
        tables: image(Prepare::PageTables, TABLE_BYTES, &|buffer| {
            layout.page_tables(buffer).is_ok()
        })?,
        load: image(Prepare::LoadImage, load.image_size(), &|buffer| {
            let (shadow, wpr) = (layout.shadow(), layout.wpr());
            load.load_image_with_shadow(shadow, wpr, REGION_BYTES, debug, buffer)
                .is_ok()
        })?,
        unload: image(Prepare::UnloadFirmware, unload.image_size(), &|buffer| {
            unload.unload_image(debug, buffer).is_ok()
        })?,
    })
}

/// Starts FECS and GPCCS. On an error nothing is held: the falcons are stopped and the region is
/// released again.
#[inline(never)]
pub(super) fn start(
    guard: &mut LockedGpuRegisters,
    firmware: Firmware,
    pack: Option<&LoadedPack>,
    vram_bytes: u64,
) -> Result<SignedGr, i32> {
    let pci = guard.pci_token();
    // Another card, or an earlier session of this one, may have stopped it since this open began.
    // SAFETY: the token of the adapter this guard holds.
    match unsafe { nv_rs_gp100_check_stopped(pci) } {
        0 => {}
        error => return Err(error),
    }
    let Firmware { mut state, records } = firmware;
    let failed = |(step, error): (Prepare, i32)| note_failure(pci, step as u32, error);
    let State {
        files,
        session,
        topology,
        sizes,
    } = state.get();
    let bootloader = files[ACR_BL].bytes();
    let load = AcrFirmware::from_records(&records.acr(), bootloader)
        .map_err(|_| failed((Prepare::LoadFirmware, -22)))?;
    let unload = AcrFirmware::parse(files[ACR_UNLOAD].bytes(), bootloader)
        .map_err(|_| failed((Prepare::UnloadFirmware, -22)))?;
    let layout =
        Layout::new(vram_bytes).ok_or_else(|| failed((Prepare::VideoMemory, -28)))?;
    let debug = debug_mode(guard)
        .map_err(|error| failed((Prepare::DebugFuse, error.errno())))?;
    let sw_nonctx = records.list(REGION_NONCTX);
    let region = || {
        let pack = pack.and_then(|pack| pack.pack().ok()).ok_or(-22)?;
        let hwcfg = RegisterIo::read32(&mut *guard, PMU_HWCFG).map_err(|_| -5)?;
        region_image(&pack, layout, debug, hwcfg)
    };
    let buffers = prepare(region, sw_nonctx, layout, debug, &load, &unload).map_err(failed)?;
    let boot_vector = boot_vector(buffers.region.as_slice())
        .ok_or_else(|| failed((Prepare::PmuFirmware, -22)))?;
    let mut storage = new_transport().ok_or_else(|| failed((Prepare::PmuFirmware, -12)))?;
    // SAFETY: `new_transport` has written it.
    let transport = unsafe { storage.get().assume_init_mut() };
    let pmu = PmuFirmware {
        boot_vector,
        transport,
    };
    let images = Images {
        region: buffers.region.as_slice(),
        tables: buffers.tables.as_slice(),
        load: AcrImage {
            bytes: buffers.load.as_slice(),
            firmware: &load,
        },
        unload: AcrImage {
            bytes: buffers.unload.as_slice(),
            firmware: &unload,
        },
    };
    REGIONS.set(card(pci), true);
    let started = secure_boot::start(guard, session, layout, &images, pmu, |guard| {
        *topology = gp100_gr_init::init(&mut RegsGoldenIo(guard), sw_nonctx)?;
        Ok(())
    });
    *sizes = started.map_err(|error| {
        let what = match error {
            Error::Refused => {
                c"gp100_signed_gr: this board refuses the signed ACR firmware (PMU mailbox 0x10)"
            }
            Error::Busy => {
                c"gp100_signed_gr: a runlist or BAR1 is in use, the card was left as it was"
            }
            Error::Protected => c"gp100_signed_gr: not started, the card was left as it was",
            Error::Voltage => {
                c"gp100_signed_gr: a voltage register CHANGED while the PMU firmware ran, the PMU was stopped; shut the machine down; see bringup notes 4c470367 and 4c47037c"
            }
            Error::Unreadable => {
                c"gp100_signed_gr: a voltage register did not read, the PMU was stopped, see bringup notes 4c47037d and 4c47033x"
            }
            Error::PmuFirmware => {
                c"gp100_signed_gr: the PMU firmware did not answer as expected and was stopped, see bringup notes 4c47037x and 4c47038x"
            }
            _ => c"gp100_signed_gr: FECS and GPCCS did not start, see bringup notes 4c47033x",
        };
        log(pci, what, error.errno());
        stop_if_distrusted(pci, session);
        note_region(pci, session);
        error.errno()
    })?;
    let ctx_size = sizes.main;
    Ok(SignedGr {
        ctx_size,
        unload_image: buffers.unload,
        state,
        records,
    })
}

/// Compares the voltage while the card is in use, with the registers locked for a dozen reads. A
/// change, or a register that does not read, stops the PMU's firmware and refuses every later open.
/// What is open runs on, so that a program can end and the card can be released.
/// # Safety
/// Sleepable process context, and the caller holds no register guard.
#[inline(never)]
pub(super) unsafe fn check_in_use(lease: &GpuLease, gr: &mut SignedGr) {
    // SAFETY: the caller's contract.
    let Ok(mut guard) = (unsafe { lease.lock_register_io() }) else {
        return;
    };
    let session = &mut gr.state.get().session;
    if let Err(error) = secure_boot::check_in_use(&mut guard, session) {
        let what = if error == Error::Voltage {
            c"gp100_signed_gr: a voltage register CHANGED while the card was in use, the PMU was stopped; end every program and shut the machine down"
        } else {
            c"gp100_signed_gr: a voltage register does not read any more, the PMU was stopped; end every program on this card"
        };
        log(guard.pci_token(), what, error.errno());
        stop_if_distrusted(guard.pci_token(), session);
    }
}

/// Stops the falcons and releases the region. The caller has stopped every channel. No error
/// returns before the falcons are stopped. After `graphics_failed`, FECS and GPCCS did not do their
/// work though they had started, and the PMU's firmware is not started again.
#[inline(never)]
pub(super) fn retire(
    guard: &mut LockedGpuRegisters,
    gr: SignedGr,
    graphics_failed: bool,
) -> Result<(), i32> {
    let SignedGr {
        unload_image,
        mut state,
        ..
    } = gr;
    let State { files, session, .. } = state.get();
    // `start` has parsed the same bytes. Should they have changed, the falcons are stopped anyway.
    let firmware = AcrFirmware::parse(files[ACR_UNLOAD].bytes(), files[ACR_BL].bytes()).ok();
    if firmware.is_none() {
        let what = c"gp100_signed_gr: the unload firmware in memory is damaged";
        log(guard.pci_token(), what, -22);
    }
    let unload = firmware.as_ref().map(|firmware| AcrImage {
        bytes: unload_image.as_slice(),
        firmware,
    });
    let result = if graphics_failed {
        secure_boot::stop_after_failure(guard, session, unload)
    } else {
        secure_boot::stop(guard, session, unload)
    };
    if let Err(error) = result {
        let what = match error {
            Error::Voltage => {
                c"gp100_signed_gr: a voltage register CHANGED while the card was open; shut the machine down"
            }
            Error::Unreadable => {
                c"gp100_signed_gr: a voltage register did not read when the card was released"
            }
            _ => c"gp100_signed_gr: the graphics engine was not released cleanly",
        };
        log(guard.pci_token(), what, error.errno());
    }
    note_region(guard.pci_token(), session);
    stop_if_distrusted(guard.pci_token(), session);
    result.map_err(Error::errno)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_changed_voltage_stops_the_other_cards() {
        const CARDS: [u32; 3] = [0x0200, 0x0300, 0x1_0200];
        let stops = Stops::new();
        let reasons = || CARDS.map(|card| stops.reason(card));
        assert_eq!(reasons(), [0; 3]);
        stops.add(CARDS[0], Stop::Unreadable);
        // The first reason of a card stays.
        stops.add(CARDS[0], Stop::Firmware);
        assert_eq!(reasons(), [Stop::Unreadable as u32, 0, 0]);
        stops.add(CARDS[1], Stop::Firmware);
        assert_eq!(reasons(), [Stop::Unreadable as u32, Stop::Firmware as u32, 0]);
        stops.add(CARDS[1], Stop::Voltage);
        assert_eq!(reasons()[2], Stop::Voltage as u32);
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
}
