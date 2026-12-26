//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] runs `nv_rs_core::gpu::gp100_secure_boot`: the high-secure ACR on the PMU protects a
//! region of video memory that holds the firmware of FECS, GPCCS and the PMU, and the PMU's loads the
//! other two out of it. [`recover`] does that last part again after a program has left graphics hung.
//! [`retire`] releases the region again, without which no other driver can start the card. A session
//! that could not release it is kept for one more try when the card may answer again, see [`KEPT`].
//!
//! The firmware is that of driver 580.178.04 in `gp100.fw` ([`Records`]). Two files come from
//! linux-firmware's `nvidia/gp100`: the ACR's bootloader and its unload image, which releases the
//! region again (stock divergence SD-262).
use crate::{
    devinit_bringup::HeapBuf,
    firmware_pack::{FirmwareFile, LoadedPack},
    ga10x_gsp::Heap,
    gpu::{self, GpuLease, KernelGpu, LockedGpuRegisters},
    gpu_registry::MAX_GPUS,
    pmu_bringup::RegsGoldenIo,
};
use core::{
    ffi::{c_void, CStr},
    mem::MaybeUninit,
    ptr,
    sync::atomic::{fence, AtomicPtr, AtomicU64, Ordering},
};
use nv_rs_core::gpu::{
    firmware_pack::Pack,
    firmware_unpack::{self, Workspace},
    gp100_acr::{AcrFirmware, LoadRecords},
    gp100_gr_init::{self, Topology},
    gp100_inforom,
    gp100_secure_boot::{
        self as secure_boot,
        firmware::{boot_vector, PmuFirmware},
        graphics::ContextSizes,
        memory::{AcrImage, Images, Layout, REGION_BYTES, TABLE_BYTES},
        pmu::debug_mode,
        recovery::{self, RecoveryStep},
        Error, Host, Session,
    },
    gr_golden::GoldenRegions,
    gr_netlist::{self, Netlist},
    pmu_fbq::Transport,
    vbios_devinit::{parse_inforom_pbl_entries_with_checksum, PblEntries},
    wpr_blob::{self, Composed, Gp100Inputs, Placed},
};
use nv_rs_core::le::idx;

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
    fn nv_rs_gp100_gr_recovery() -> bool;
    fn nv_rs_gp100_check_stopped(pci: *mut c_void) -> i32;
    fn nv_rs_going_down() -> bool;
    fn nv_rs_runtime_gr_reset_complete(pci: *mut c_void, rc: i32);
    fn nv_rs_gp100_signed_gr_log(pci: *mut c_void, main: u32, zcull: u32, pm: u32);
    fn nv_rs_pci_bdf(
        pci: *mut c_void,
        domain: *mut u16,
        bus: *mut u8,
        device: *mut u8,
        function: *mut u8,
    ) -> bool;
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_legacy_fw_log(pci: *mut c_void, what: *const u8, err: i32);
    fn nv_rs_boot_input_sha256(buffer: *const c_void, bytes: usize, out: *mut [u8; 32]) -> i32;
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_os_schedule_tick();
}

/// What failed before the signed start wrote a register, a [`Prepare`] value, then the errno.
const NOTE_PREPARE_STEP: u32 = 0x4c47_0301;
const NOTE_PREPARE_ERROR: u32 = 0x4c47_0302;

/// The numbers are those of the first code that started a Tesla P100 this way, so that logs stay
/// comparable. The gaps are steps this module does not have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Prepare {
    /// PGRAPH's register list in the netlist is missing, or names other registers.
    NonContextList = 7,
    RegionImage = 8,
    LoadFirmware = 9,
    LoadImage = 10,
    UnloadFirmware = 11,
    PageTables = 12,
    /// The PMU's debug fuse, or its configuration word.
    DebugFuse = 13,
    /// The region has no place in this much video memory.
    VideoMemory = 14,
    /// `gp100.fw` is missing or no container, or an older one without the graphics records.
    Pack = 15,
    AcrRecords = 16,
    Netlist = 17,
    PmuFirmware = 18,
    /// The list of retired pages does not read, or one of them is where the region goes.
    RetiredPages = 19,
    /// A record of `gp100.fw` differs from its SHA-256, or the SHA-256 could not be computed.
    Checksum = 20,
    /// `p100_hbm_ndiv` asks for another memory clock.
    MemoryClock = 21,
    BootloaderFile = 0x100,
    UnloadFile = 0x101,
}

type Failed = (Prepare, i32);

/// The error number of [`Prepare::Checksum`] when a record is damaged.
const DAMAGED: i32 = -22;

const ACR_BOOTLOADER: &CStr = c"nvidia/gp100/acr/bl.bin";
const ACR_UNLOAD: &CStr = c"nvidia/gp100/acr/ucode_unload.bin";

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
/// Room for a decoded record of the region; the largest is the PMU's image with 0x2d000 bytes.
const REGION_RECORD_BYTES: usize = 0x4_0000;
/// Netlist regions: `sw_bundle_init`, `sw_ctx_load`, `sw_non_ctx_load` and `sw_method_init`.
const REGION_BUNDLE_INIT: u32 = 4;
const REGION_CTX: u32 = 5;
const REGION_NONCTX: u32 = 6;
const REGION_METHOD_INIT: u32 = 7;
const PMU_HWCFG: u32 = 0x10_a108;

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
    fn recovery_step(&mut self, step: RecoveryStep, errno: i32, microseconds: u64) {
        crate::rmapi_engine::log_recovery_step(self.pci_token(), step as u8, errno, microseconds);
    }
}

/// The records of `gp100.fw` that are used decoded.
struct Records {
    /// [`ACR_RECORDS`] one after the other.
    acr: HeapBuf,
    netlist: HeapBuf,
}

impl Records {
    #[inline(never)]
    fn decode(pack: &Pack<'_>) -> Result<Self, Failed> {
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

/// Unpacks the records of the region once; the netlist is unpacked already. A checksum covers the
/// stored bytes, not the header that says how to unpack them.
#[inline(never)]
fn unpack_region_records(pack: &Pack<'_>) -> Result<(), i32> {
    // SAFETY: all-zero is a valid `Workspace`, which says so itself.
    let mut workspace = unsafe { Heap::<Workspace>::zeroed() }.ok_or(-12)?;
    let mut scratch = HeapBuf::alloc(REGION_RECORD_BYTES).ok_or(-12)?;
    let [_netlist, records @ ..] = &wpr_blob::GP100_IMAGE_RECORDS;
    for &descriptor in records {
        let record = pack.descriptor(descriptor).ok_or(-2)?;
        let size = record.header.decoded_size as usize;
        let output = scratch.as_mut_slice().get_mut(..size).ok_or(-22)?;
        decode(pack, descriptor, output, workspace.get())?;
    }
    Ok(())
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

/// Compares every record a start uses with the SHA-256 the extractor wrote for it. What reads the
/// records later would not notice each damage, a changed value in the netlist for one.
#[inline(never)]
fn compare_checksums(pack: &Pack<'_>) -> Result<(), Failed> {
    let acr = ACR_RECORDS.iter().map(|&(descriptor, _)| descriptor);
    for descriptor in acr.chain(wpr_blob::GP100_IMAGE_RECORDS) {
        // The caller knows that the image's records are there.
        let record = pack.descriptor(descriptor);
        let record = record.ok_or((Prepare::AcrRecords, -2))?;
        let (stored, mut sha256) = (record.stored, [0; 32]);
        // SAFETY: the bytes stay as they are while `pack` is borrowed, `sha256` is a local, and
        // `collect` runs in process context.
        let error = unsafe {
            nv_rs_boot_input_sha256(stored.as_ptr().cast(), stored.len(), &mut sha256)
        };
        if error != 0 {
            return Err((Prepare::Checksum, error));
        }
        if !idx::eq(&sha256, record.stored_sha256) {
            return Err((Prepare::Checksum, DAMAGED));
        }
    }
    Ok(())
}

/// Whether the module parameter `gp100_signed_gr` is on.
pub(super) fn enabled() -> bool {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    unsafe { nv_rs_gp100_signed_gr() }
}

/// Whether the module parameter `gp100_gr_recovery` is on too: [`recover`] after a program error.
pub(super) fn recovery_enabled() -> bool {
    // SAFETY: as in `enabled`.
    unsafe { nv_rs_gp100_gr_recovery() }
}

/// Whether the start may run on the board with PCI device id `device`: only the Tesla P100 PCIe
/// 16 GB has run it. The 12 GB and SXM2 boards have the same chip. On any other board it says so in
/// the log, and the caller takes the path of the parameter's value 0.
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
    records: Records,
    bootloader: FirmwareFile,
    unload: FirmwareFile,
}

impl Firmware {
    #[inline(never)]
    fn load_acr(&self) -> Result<AcrFirmware<'_>, Failed> {
        AcrFirmware::from_records(&self.records.acr(), self.bootloader.bytes())
            .map_err(|_| (Prepare::LoadFirmware, -22))
    }

    #[inline(never)]
    fn unload_acr(&self) -> Result<AcrFirmware<'_>, Failed> {
        AcrFirmware::parse(self.unload.bytes(), self.bootloader.bytes())
            .map_err(|_| (Prepare::UnloadFirmware, -22))
    }

    /// PGRAPH's registers outside a context.
    fn sw_nonctx(&self) -> &[u8] {
        self.records.list(REGION_NONCTX)
    }
}

fn log(pci: *mut c_void, what: &CStr, error: i32) {
    // SAFETY: a NUL-terminated string and the token of the adapter the caller holds.
    unsafe { nv_rs_legacy_fw_log(pci, what.as_ptr().cast(), error) };
}

/// Keeps for a shutdown whether the region is held, and logs one that stays protected.
fn note_region(pci: *mut c_void, session: &Session) {
    let held = session.still_protected();
    REGIONS.set(card(pci), held);
    if held {
        log_protected(pci);
    }
}

/// The region outlives the driver when its unload fails. Bounds that do not read count as protected.
fn log_protected(pci: *mut c_void) {
    let what = c"gp100_signed_gr: a video memory region is, or may be, STILL PROTECTED; cut the machine's power before NVIDIA's driver is loaded";
    log(pci, what, Error::Protected.errno());
}

/// A line for the log and its error number.
type Line = (&'static CStr, i32);

/// The reset that should have stopped the PMU failed. The lines about the voltage do not say
/// whether the PMU was stopped, because this one does.
const PMU_RUNS: Line = (
    c"gp100_signed_gr: the PMU was NOT STOPPED, its firmware may still change the voltage; end every program and shut the machine down",
    -5,
);

/// The cards whose region the signed firmware may hold: a start began, or found one protected, and
/// no release has worked since. 0, or a card with [`Regions::HELD`].
struct Regions([AtomicU64; MAX_GPUS]);

static REGIONS: Regions = Regions::new();

impl Regions {
    const HELD: u64 = 1 << 32;

    const fn new() -> Self {
        Self([const { AtomicU64::new(0) }; MAX_GPUS])
    }

    /// Nobody else calls this for `card` at the same time: its runtime worker or a direct open
    /// does, and [`nv_rs_gp100_release_late`] only after a session that no start can follow.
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

    /// The slot of `card`, which it has while its region is held.
    fn slot(&self, card: u32) -> Option<usize> {
        let entry = Self::HELD | u64::from(card);
        self.0.iter().position(|slot| slot.load(Ordering::Acquire) == entry)
    }

    fn held(&self, card: u32) -> bool {
        self.slot(card).is_some()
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

/// Why a card must not be started again before the module is loaded again. `gpu_owner.c` has a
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
    /// A register was not put back, or the region was not released. The next start would take what
    /// is there for the card's own value.
    Restore = 4,
}

impl Stop {
    fn of(session: &Session) -> Option<Self> {
        if session.voltage_changed() {
            Some(Self::Voltage)
        } else if session.distrusted() {
            Some(Self::Firmware)
        } else if session.unreadable() {
            Some(Self::Unreadable)
        } else if session.needs_stop() {
            Some(Self::Restore)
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
        let every = stop == Stop::Voltage;
        let card = if every { Self::EVERY } else { card };
        let entry = u64::from(card) << 32 | stop as u64;
        for slot in &self.0 {
            match slot.compare_exchange(0, entry, Ordering::AcqRel, Ordering::Acquire) {
                Err(taken) if (taken >> 32) as u32 != card => {}
                _ => return,
            }
        }
        // No slot is left, so every card stops.
        let entry = u64::from(Self::EVERY) << 32 | stop as u64;
        self.0[0].store(entry, Ordering::Release);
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

/// The card's place in the machine, which stays the same when it is bound again, or
/// [`Stops::EVERY`] when nobody knows the place.
fn card(pci: *mut c_void) -> u32 {
    let (mut domain, mut bus, mut device, mut function) = (0u16, 0u8, 0u8, 0u8);
    // SAFETY: the token of an adapter the caller holds, and four locals.
    if !unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut device, &mut function) } {
        return Stops::EVERY;
    }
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

/// The sessions that ended with the region still protected, or that nobody could end, with their
/// firmware and unload image. Without them only a power cut would be left when the registers can be
/// reached again. [`nv_rs_gp100_release_late`] gives each of them one more try then.
///
/// A session is under the number of its card's slot in [`REGIONS`], and only while the card has
/// that slot. [`STOPS`] has the card before the session is kept, so no start comes between.
struct Kept([AtomicPtr<SignedGr>; MAX_GPUS]);

static KEPT: Kept = Kept::new();

impl Kept {
    const fn new() -> Self {
        Self([const { AtomicPtr::new(ptr::null_mut()) }; MAX_GPUS])
    }

    fn slot(&self, card: u32) -> Option<&AtomicPtr<SignedGr>> {
        self.0.get(REGIONS.slot(card)?)
    }

    fn swap(&self, card: u32, new: *mut SignedGr) -> Option<Heap<SignedGr>> {
        let old = self.slot(card).map_or(new, |slot| slot.swap(new, Ordering::AcqRel));
        // SAFETY: every pointer here is null or from `Heap::into_raw`, and whoever swaps it out is
        // its only owner. Without a slot that is `new` itself.
        unsafe { Heap::from_raw(old) }
    }

    /// Without a slot for the card the session is freed: its region is not held any more.
    fn put(&self, card: u32, session: Heap<SignedGr>) {
        drop(self.swap(card, session.into_raw()));
    }

    fn take(&self, card: u32) -> Option<Heap<SignedGr>> {
        self.swap(card, ptr::null_mut())
    }

    fn has(&self, card: u32) -> bool {
        self.slot(card).is_some_and(|slot| !slot.load(Ordering::Acquire).is_null())
    }
}

/// The end of a session: [`KEPT`] gets it if it left the region held. Otherwise it is freed here,
/// and also when there is no memory for it.
#[inline(never)]
fn keep_if_held(pci: *mut c_void, gr: SignedGr) {
    // A start that found the region protected cannot release it.
    if !gr.session.as_ref().needs_stop() {
        return;
    }
    if let Some(kept) = boxed(|| gr) {
        KEPT.put(card(pci), kept);
    }
}

/// The one late try for the session of this card in [`KEPT`]. It goes back there only when the
/// region is still protected. The card stays refused in any case.
#[inline(never)]
fn release_kept<H: Host>(pci: *mut c_void, host: &mut H) {
    let Some(mut kept) = KEPT.take(card(pci)) else {
        return;
    };
    let gr = kept.get();
    let cleared = gr.with_unload(pci, |session, unload| {
        let late = secure_boot::stop_late(host, session, unload);
        log_failed_stop(pci, late.map(|_| ()));
        conclude(pci, session);
        late == Ok(true)
    });
    KEPT.put(card(pci), kept);
    if !REGIONS.held(card(pci)) {
        let what = if cleared {
            c"gp100_signed_gr: a RESET of the card has cleared its registers, so nothing is protected any more and nothing was put back; this card stays refused until the module is loaded again"
        } else {
            c"gp100_signed_gr: a late try RELEASED the video memory region, nothing is protected any more; this card stays refused until the module is loaded again"
        };
        log(pci, what, 0);
    }
}

/// One more try to release a region that the end of a session left protected, for the moments when
/// the card may answer again: after the recovery from a PCIe error, before the driver gives the
/// card up, and when the machine goes down. Without a session in [`KEPT`] this does nothing. After
/// the `last` one the session is freed, whatever came of it.
///
/// # Safety
/// `pci` is the token of a live adapter, `storage` is the same adapter's, and the rest is as for
/// [`gpu::with_registers_in_callback`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gp100_release_late(
    storage: *mut KernelGpu,
    pci: *mut c_void,
    last: bool,
) {
    if !KEPT.has(card(pci)) {
        return;
    }
    let late = |guard: &mut LockedGpuRegisters| release_kept(pci, guard);
    // SAFETY: the caller's contract.
    if let Err(error) = unsafe { gpu::with_registers_in_callback(storage, late) } {
        log(pci, NO_ACCESS, error);
    }
    if last {
        drop(KEPT.take(card(pci)));
    }
}

/// The end of a session that failed or was stopped. Only the session knows what the registers were,
/// so what was not put back gets one more try here. A region that is still protected does too: the
/// unload image does not run after a reset of GR that failed, and this call tries that reset again.
#[inline(never)]
fn finish<H: Host>(
    pci: *mut c_void,
    host: &mut H,
    session: &mut Session,
    unload: Option<AcrImage<'_>>,
) {
    if session.needs_stop() {
        // The session says below what is left.
        let _ = secure_boot::stop(host, session, unload);
    }
    conclude(pci, session);
}

/// What the log, a shutdown and the later opens get to know of a session that has ended.
fn conclude(pci: *mut c_void, session: &Session) {
    note_region(pci, session);
    if session.needs_stop() && !session.still_protected() {
        let what = c"gp100_signed_gr: the card's registers were NOT PUT BACK, see bringup note 4c470360; cut the machine's power before another driver uses the card";
        log(pci, what, -5);
    }
    if session.pmu_runs() {
        log(pci, PMU_RUNS.0, PMU_RUNS.1);
    }
    refuse_if_stopped(pci, session);
}

/// Refuses every later open when the session says that the card must not be started again.
fn refuse_if_stopped(pci: *mut c_void, session: &Session) {
    if let Some(stop) = Stop::of(session) {
        refuse(pci, stop);
    }
}

fn refuse(pci: *mut c_void, stop: Stop) {
    STOPS.add(card(pci), stop);
    let what = if stop == Stop::Voltage {
        c"gp100_signed_gr: STOPPED, every later open of a P100 is refused until the module is loaded again; look at the card first"
    } else {
        c"gp100_signed_gr: STOPPED, every later open of this card is refused until the module is loaded again; look at the card first"
    };
    log(pci, what, -5);
}

/// Notes and logs what failed before the signed start wrote a register.
fn report(pci: *mut c_void, (step, error): Failed) -> i32 {
    // SAFETY: the callers pass the token of the adapter they hold.
    unsafe {
        nv_rs_bringup_note(pci, NOTE_PREPARE_STEP, step as u32);
        nv_rs_bringup_note(pci, NOTE_PREPARE_ERROR, error as u32);
    }
    let what = match step {
        // Its log line is out already.
        Prepare::Pack => return error,
        Prepare::Checksum if error == DAMAGED => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw is damaged, a record does not match its checksum; extract it again (docs/INSTALL.md)"
        }
        Prepare::Checksum => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw was not checked, the kernel computed no SHA-256 (CONFIG_CRYPTO_SHA256)"
        }
        Prepare::AcrRecords | Prepare::Netlist | Prepare::NonContextList => {
            c"gp100_signed_gr: nvidia-rs/580.178.04/gp100.fw lacks a usable record of the signed graphics start; extract it again (docs/INSTALL.md)"
        }
        Prepare::BootloaderFile => {
            c"gp100_signed_gr: nvidia/gp100/acr/bl.bin did not load; install linux-firmware's files for GP100"
        }
        Prepare::UnloadFile => {
            c"gp100_signed_gr: nvidia/gp100/acr/ucode_unload.bin did not load; install linux-firmware's files for GP100"
        }
        Prepare::LoadFirmware => {
            c"gp100_signed_gr: nvidia/gp100/acr/bl.bin or the ACR in gp100.fw is not usable"
        }
        Prepare::UnloadFirmware => {
            c"gp100_signed_gr: nvidia/gp100/acr/ucode_unload.bin is not usable"
        }
        Prepare::MemoryClock => {
            c"gp100_signed_gr: not started, the signed firmware and another memory clock (p100_hbm_ndiv, p100_hbm_ndiv_map) were never tried together; leave one of them out"
        }
        Prepare::VideoMemory => {
            c"gp100_signed_gr: not started, this much video memory has no place for the protected region"
        }
        Prepare::RetiredPages if error == -28 => {
            c"gp100_signed_gr: not started, a retired page of this card is where the protected region goes"
        }
        Prepare::RetiredPages => {
            c"gp100_signed_gr: not started, the list of retired pages does not read from the card's InfoROM"
        }
        Prepare::DebugFuse => c"gp100_signed_gr: not started, the PMU's registers do not read",
        Prepare::RegionImage
        | Prepare::LoadImage
        | Prepare::PageTables
        | Prepare::PmuFirmware => {
            c"gp100_signed_gr: not started, an image for the protected region was not made, see bringup note 4c470301"
        }
    };
    log(pci, what, error);
    error
}

/// Requests every firmware file and checks what a start uses of them, so that a missing or damaged
/// one fails the open before the card is set up. `pack` is the caller's `gp100.fw`, or the errno
/// that kept it from loading, which the caller has logged. `hbm_ndiv` is what `p100_hbm_ndiv` asks
/// for: anything but 0 is refused here, before the caller changes that clock.
/// # Safety
/// `pci` is the live adapter token of the calling owner, which is in sleepable process context
/// without spinlocks held.
pub(super) unsafe fn request(
    pci: *mut c_void,
    pack: Result<&LoadedPack, i32>,
    hbm_ndiv: u8,
) -> Result<Firmware, i32> {
    // Stock divergence SD-262.
    if hbm_ndiv != 0 {
        return Err(report(pci, (Prepare::MemoryClock, -22)));
    }
    // SAFETY: the caller's contract.
    unsafe { collect(pci, pack) }.map_err(|failed| report(pci, failed))
}

/// # Safety
/// As [`request`].
#[inline(never)]
unsafe fn collect(pci: *mut c_void, pack: Result<&LoadedPack, i32>) -> Result<Firmware, Failed> {
    let pack = pack.map_err(|error| (Prepare::Pack, error))?;
    let damaged = (Prepare::Checksum, DAMAGED);
    let pack = pack.pack().map_err(|_| damaged)?;
    let old = wpr_blob::Error::Unsupported(wpr_blob::Unsupported::Gp100GraphicsRecords);
    match wpr_blob::gp100_scratch_bytes(&pack) {
        Ok(_) => {}
        Err(error) if error == old => {
            // SAFETY: the text is NUL-terminated by its definition; `pci` is the caller's token.
            unsafe { nv_rs_legacy_fw_log(pci, wpr_blob::GP100_OLD_PACK_LOG.as_ptr(), -22) };
            return Err((Prepare::Pack, -22));
        }
        Err(_) => return Err(damaged),
    }
    compare_checksums(&pack)?;
    wpr_blob::check_gp100_stored_records(&pack).map_err(|_| (Prepare::AcrRecords, -22))?;
    let records = Records::decode(&pack)?;
    unpack_region_records(&pack).map_err(|error| (Prepare::AcrRecords, error))?;
    let file = |step, name: &CStr| {
        // SAFETY: the caller's contract; the name is NUL-terminated.
        unsafe { FirmwareFile::request(pci, name.as_ptr().cast()) }
            .map_err(|error| (step, error.errno()))
    };
    let firmware = Firmware {
        records,
        bootloader: file(Prepare::BootloaderFile, ACR_BOOTLOADER)?,
        unload: file(Prepare::UnloadFile, ACR_UNLOAD)?,
    };
    if !gp100_gr_init::sw_nonctx_ok(firmware.sw_nonctx()) {
        return Err((Prepare::NonContextList, -22));
    }
    firmware.load_acr()?;
    firmware.unload_acr()?;
    Ok(firmware)
}

/// FECS and GPCCS run, their context sizes are read, and the region is held until [`retire`].
#[must_use = "the region stays protected until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    graphics: Heap<Graphics>,
    firmware: Firmware,
    unload_image: HeapBuf,
    session: Heap<Session>,
    transport: Heap<Transport>,
}

// The compiler moves a larger value with a call of `memcpy`, which the module must not have.
const _: () = assert!(core::mem::size_of::<SignedGr>() <= 128);

/// What the start read from the card.
struct Graphics {
    sizes: ContextSizes,
    /// The active GPCs, TPCs, PPCs and ROP units.
    topology: Topology,
}

impl Graphics {
    fn new() -> Option<Heap<Self>> {
        // SAFETY: all-zero is a valid `Graphics`: integers only.
        unsafe { Heap::zeroed() }
    }
}

impl SignedGr {
    /// The one line of a start that worked.
    pub(super) fn log_running(&self, pci: *mut c_void) {
        let ContextSizes { main, zcull, pm } = self.graphics.as_ref().sizes;
        // SAFETY: the caller passes the token of the adapter it holds; the rest are numbers.
        unsafe { nv_rs_gp100_signed_gr_log(pci, main, zcull, pm) };
    }

    pub(super) fn topology(&self) -> &Topology {
        &self.graphics.as_ref().topology
    }

    /// The input of `gr_golden::gp100`: the geometry with `sw_ctx`, `sw_bundle_init` and
    /// `sw_method_init`.
    pub(super) fn golden_regions(&self) -> GoldenRegions<'_> {
        let mut regions = self.topology().regions();
        let records = &self.firmware.records;
        regions.sw_ctx_load = records.list(REGION_CTX);
        regions.sw_bundle_init = records.list(REGION_BUNDLE_INIT);
        regions.sw_method_init = records.list(REGION_METHOD_INIT);
        regions
    }

    /// `end` with the session and its unload image.
    fn with_unload<T>(
        &mut self,
        pci: *mut c_void,
        end: impl FnOnce(&mut Session, Option<AcrImage<'_>>) -> T,
    ) -> T {
        // `start` has parsed the same bytes. Should they have changed, the falcons are stopped
        // anyway.
        let unload = self.firmware.unload_acr().ok();
        if unload.is_none() {
            let what = c"gp100_signed_gr: the unload firmware in memory is damaged";
            log(pci, what, -22);
        }
        let unload = unload.as_ref().map(|firmware| AcrImage {
            bytes: self.unload_image.as_slice(),
            firmware,
        });
        end(self.session.get(), unload)
    }
}

/// A value, written in place: it may be too large for the kernel's stack.
#[inline(never)]
fn boxed<T>(value: impl FnOnce() -> T) -> Option<Heap<T>> {
    // SAFETY: `MaybeUninit` takes any bit pattern, and the storage becomes one of `T` only after
    // the value was written.
    unsafe {
        let mut storage = Heap::<MaybeUninit<T>>::zeroed()?;
        storage.get().as_mut_ptr().write(value());
        Heap::from_raw(storage.into_raw().cast())
    }
}

fn on_heap<T: Default>() -> Option<Heap<T>> {
    boxed(T::default)
}

/// The InfoROM's list of retired pages, as stored and as read.
struct PageList {
    object: [u8; 1536],
    entries: PblEntries,
}

/// The region's place in `vram_bytes` of video memory. There is only one, so the start is refused
/// when a page of it is retired, with ECC or without. It is also refused when the list does not
/// read: whether the memory is good would only show after the region is protected (stock divergence
/// SD-262).
#[inline(never)]
fn place(vram_bytes: u64, rom: impl FnMut(u64) -> Option<u32>) -> Result<Layout, Failed> {
    let layout = Layout::new(vram_bytes, &[]).ok_or((Prepare::VideoMemory, -28))?;
    // SAFETY: all-zero is a valid `PageList`: integers only.
    let list = unsafe { Heap::<PageList>::zeroed() };
    let mut list = list.ok_or((Prepare::RetiredPages, -12))?;
    let PageList { object, entries } = list.get();
    let unreadable = (Prepare::RetiredPages, -5);
    let bytes = gp100_inforom::read_pbl_into(rom, object).ok_or(unreadable)?;
    let object = object.get(..bytes).ok_or(unreadable)?;
    // Each block of the file system has a checksum, so nobody keeps that of the object up to date.
    parse_inforom_pbl_entries_with_checksum(object, false, entries).map_err(|_| unreadable)?;
    let with_ecc = entries.ecc_on.iter().take(entries.count);
    let without = entries.ecc_off.iter().take(entries.count);
    for &page in with_ecc.chain(without) {
        let retired = [u64::from(page) << 12];
        Layout::new(vram_bytes, &retired).ok_or((Prepare::RetiredPages, -28))?;
    }
    Ok(layout)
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

/// The PMU's configuration word, with the size of its memories.
fn pmu_hwcfg(host: &mut impl Host) -> Result<u32, i32> {
    secure_boot::read(host, PMU_HWCFG).map_err(Error::errno)
}

#[inline(never)]
fn prepare(
    region: impl FnOnce() -> Result<HeapBuf, i32>,
    layout: Layout,
    debug: bool,
    load: &AcrFirmware<'_>,
    unload: &AcrFirmware<'_>,
) -> Result<Buffers, Failed> {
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

/// Marks the region as held, or says why the card must not be started. Another card, or an earlier
/// session of this one, may have stopped it since this open began, or the machine goes down.
///
/// The mark comes first. A shutdown looks for it after it has begun, so it waits for this start, or
/// the start ends here.
fn mark_region(pci: *mut c_void) -> Result<(), i32> {
    let held = REGIONS.held(card(pci));
    REGIONS.set(card(pci), true);
    // Pairs with the barrier in `nv_rs_gpu_owner_runtime_stop_at_shutdown`.
    fence(Ordering::SeqCst);
    // SAFETY: the token of the adapter whose registers the caller holds.
    match unsafe { nv_rs_gp100_check_stopped(pci) } {
        0 => Ok(()),
        error => {
            REGIONS.set(card(pci), held);
            Err(error)
        }
    }
}

/// Starts FECS and GPCCS. On an error the caller holds nothing: the falcons are stopped and the
/// region is released again, or the log says that it is not and [`KEPT`] has the session. No
/// channel may exist.
#[inline(never)]
pub(super) fn start(
    guard: &mut LockedGpuRegisters,
    firmware: Firmware,
    pack: Option<&LoadedPack>,
    vram_bytes: u64,
) -> Result<SignedGr, i32> {
    let pci = guard.pci_token();
    #[cfg(test)]
    if tests::start_works() {
        return Ok(tests::running(firmware));
    }
    let failed = |failed: Failed| report(pci, failed);
    let load = firmware.load_acr().map_err(failed)?;
    let unload = firmware.unload_acr().map_err(failed)?;
    let layout = place(vram_bytes, |address| guard.read(address as u32).ok()).map_err(failed)?;
    let debug = debug_mode(guard).map_err(|error| failed((Prepare::DebugFuse, error.errno())))?;
    let hwcfg = pmu_hwcfg(guard).map_err(|error| failed((Prepare::DebugFuse, error)))?;
    let region = || {
        let pack = pack.and_then(|pack| pack.pack().ok()).ok_or(-22)?;
        region_image(&pack, layout, debug, hwcfg)
    };
    let buffers = prepare(region, layout, debug, &load, &unload).map_err(failed)?;
    let boot_vector = boot_vector(buffers.region.as_slice())
        .ok_or_else(|| failed((Prepare::PmuFirmware, -22)))?;
    let no_memory = || failed((Prepare::PmuFirmware, -12));
    let mut transport = on_heap::<Transport>().ok_or_else(no_memory)?;
    let mut session = on_heap::<Session>().ok_or_else(no_memory)?;
    let mut graphics = Graphics::new().ok_or_else(no_memory)?;
    let pmu = PmuFirmware {
        boot_vector,
        transport: transport.get(),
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
    let topology = &mut graphics.get().topology;
    // Until here the card was only read.
    mark_region(pci)?;
    let started = secure_boot::start(guard, session.get(), layout, &images, pmu, |guard| {
        *topology = gp100_gr_init::init(&mut RegsGoldenIo(guard), firmware.sw_nonctx())?;
        Ok(())
    });
    let unload = images.unload;
    let started = started.map_err(|error| start_failed(guard, session.get(), unload, error));
    let mut gr = SignedGr {
        ctx_size: 0,
        graphics,
        firmware,
        unload_image: buffers.unload,
        session,
        transport,
    };
    match started {
        Ok(sizes) => {
            gr.ctx_size = sizes.main;
            gr.graphics.get().sizes = sizes;
            Ok(gr)
        }
        Err(error) => {
            keep_if_held(pci, gr);
            Err(error)
        }
    }
}

/// Logs why the library's start failed. It has undone by then what it could.
#[inline(never)]
fn start_failed(
    guard: &mut LockedGpuRegisters,
    session: &mut Session,
    unload: AcrImage<'_>,
    error: Error,
) -> i32 {
    let pci = guard.pci_token();
    let what = match error {
        Error::Refused => {
            c"gp100_signed_gr: this board refuses the signed ACR firmware (PMU mailbox 0x10)"
        }
        Error::Busy => {
            c"gp100_signed_gr: not started, an earlier driver left a runlist or BAR1 in use; the card was left as it was, reboot the machine"
        }
        Error::Protected => {
            c"gp100_signed_gr: not started, an earlier driver or start left a video memory region protected; cut the machine's power"
        }
        Error::Voltage => {
            c"gp100_signed_gr: a voltage register CHANGED while the PMU firmware ran; shut the machine down; see bringup notes 4c470367 and 4c47037c"
        }
        Error::Unreadable => {
            c"gp100_signed_gr: a voltage register did not read while the PMU firmware ran, see bringup notes 4c47037d and 4c47033x"
        }
        Error::PmuFirmware => {
            c"gp100_signed_gr: the PMU firmware did not answer as expected, see bringup notes 4c47037x and 4c47038x"
        }
        _ => c"gp100_signed_gr: FECS and GPCCS did not start, see bringup notes 4c47033x",
    };
    log(pci, what, error.errno());
    finish(pci, guard, session, Some(unload));
    error.errno()
}

/// Resets the graphics engine alone and has the PMU's firmware start FECS and GPCCS again. On an
/// error nothing runs in it, and every later open of this card is refused. When the registers cannot
/// be locked nothing is reset, and nothing is refused.
/// # Safety
/// Sleepable process context, the caller holds no register guard, and runlist 0 is paused.
#[inline(never)]
pub(super) unsafe fn recover(lease: &GpuLease, gr: &mut SignedGr) -> Result<(), i32> {
    // SAFETY: the caller's contract.
    let guard = unsafe { lease.lock_register_io() };
    let mut guard = guard.inspect_err(|&error| log(lease.pci_token(), NOT_RESET, error))?;
    let (session, transport) = (gr.session.get(), gr.transport.get());
    let (sw_nonctx, first) = (gr.firmware.sw_nonctx(), gr.graphics.as_ref());
    let init = |guard: &mut LockedGpuRegisters| {
        // The contexts in memory are for the units of the first start.
        match gp100_gr_init::init(&mut RegsGoldenIo(guard), sw_nonctx)? {
            found if found.is_same(&first.topology) => Ok(()),
            _ => Err(Error::Fault),
        }
    };
    let result = recovery::recover(&mut guard, session, transport, first.sizes, init);
    recovered(guard.pci_token(), session, result)
}

/// Answers a request of the channel engine for a reset of graphics: with `reset`, which is
/// [`recover`], or with -EOPNOTSUPP on a card that has none. When `reset` fails or does not begin,
/// graphics counts as lost. That is marked before the answer, which could let runlist 0 go on.
///
/// The engine does not ask once the machine goes down. That may have changed since, so here is one
/// more look. A reset that has begun is not broken off: the same thread serves the stop after it.
#[inline(never)]
pub(super) fn answer_reset(pci: *mut c_void, reset: Option<impl FnOnce() -> Result<(), i32>>) {
    const ENODEV: i32 = -19;
    const EOPNOTSUPP: i32 = -95;
    let result = match reset {
        None => Err(EOPNOTSUPP),
        Some(reset) => {
            // SAFETY: it only reads the state of the machine.
            let going_down = unsafe { nv_rs_going_down() };
            let result = if going_down { Err(ENODEV) } else { reset() };
            result.inspect_err(|_| crate::rmapi_engine::mark_graphics_lost(pci))
        }
    };
    // SAFETY: `pci` is the card of this runtime, whose thread took the request.
    unsafe { nv_rs_runtime_gr_reset_complete(pci, result.err().unwrap_or(0)) };
    crate::rmapi_engine::notify_gr_reset_complete(pci);
}

const NOT_RESET: &CStr = c"gp100_signed_gr: the graphics engine was NOT reset, the registers cannot be locked; end every program on this card";

/// Logs how [`recover`] ended. After an error every later open of this card is refused; after a good
/// one not, though the session needs a stop then as in all of its life.
fn recovered(pci: *mut c_void, session: &Session, result: Result<(), Error>) -> Result<(), i32> {
    for (what, error) in lines_recovered(result, session.pmu_runs()).into_iter().flatten() {
        log(pci, what, error);
    }
    if result.is_err() {
        refuse_if_stopped(pci, session);
    }
    result.map_err(Error::errno)
}

/// What a recovery tells the log. A PMU that it could not stop is tried again by [`check_in_use`].
fn lines_recovered(result: Result<(), Error>, pmu_runs: bool) -> [Option<Line>; 2] {
    let what = match result {
        Ok(()) => c"gp100_signed_gr: the graphics engine was reset and runs again",
        Err(Error::Voltage) => {
            c"gp100_signed_gr: a voltage register CHANGED while the graphics engine was reset; the video memory region is still protected: end every program, unload the module and shut the machine down"
        }
        Err(Error::Unreadable) => {
            c"gp100_signed_gr: a voltage register did not read while the graphics engine was reset; the video memory region is still protected: end every program on this card and unload the module"
        }
        Err(_) => {
            c"gp100_signed_gr: the graphics engine does NOT run again after a reset; the video memory region is still protected: end every program on this card and unload the module; see bringup notes 4c47033x and 4c47038x"
        }
    };
    let error = result.map_or_else(Error::errno, |()| 0);
    [Some((what, error)), (error != 0 && pmu_runs).then_some(PMU_RUNS)]
}

/// Compares the voltage while the card is in use, with the registers locked for a dozen reads. A
/// change, or a register that does not read, stops the PMU's firmware and refuses every later open.
/// What is open runs on, so that a program can end and the card can be released. A PMU that could
/// not be stopped is tried again at each call, and the log says so once.
/// # Safety
/// Sleepable process context, and the caller holds no register guard.
#[inline(never)]
pub(super) unsafe fn check_in_use(lease: &GpuLease, gr: &mut SignedGr) {
    // SAFETY: the caller's contract.
    let Ok(mut guard) = (unsafe { lease.lock_register_io() }) else {
        // Only for a card that is marked as removed, and a removal waits for this worker first.
        return;
    };
    let session = gr.session.get();
    let again = session.pmu_runs() && (session.distrusted() || session.unreadable());
    let result = secure_boot::check_in_use(&mut guard, session);
    let pci = guard.pci_token();
    for (what, error) in lines_in_use(again, result, session.pmu_runs()).into_iter().flatten() {
        log(pci, what, error);
    }
    if result.is_err() && !again {
        refuse_if_stopped(pci, session);
    }
}

/// What a check while the card is in use tells the log. `again`: an earlier one has found something
/// and could not stop the PMU.
fn lines_in_use(again: bool, result: Result<(), Error>, pmu_runs: bool) -> [Option<Line>; 2] {
    let error = match result {
        Ok(()) if again => return [Some((c"gp100_signed_gr: the PMU is stopped now", 0)), None],
        Err(error) if !again => error,
        _ => return [None, None],
    };
    let what = if error == Error::Voltage {
        c"gp100_signed_gr: a voltage register CHANGED while the card was in use; end every program and shut the machine down"
    } else {
        c"gp100_signed_gr: a voltage register does not read any more; end every program on this card"
    };
    [Some((what, error.errno())), pmu_runs.then_some(PMU_RUNS)]
}

/// Stops the falcons and releases the region. The caller has stopped every channel. No error
/// returns before the falcons are stopped. After `graphics_failed`, FECS and GPCCS did not do their
/// work though they had started, and the PMU's firmware is not started again.
#[inline(never)]
pub(super) fn retire(
    guard: &mut LockedGpuRegisters,
    mut gr: SignedGr,
    graphics_failed: bool,
) -> Result<(), i32> {
    #[cfg(test)]
    tests::retired(graphics_failed);
    let pci = guard.pci_token();
    let result = gr.with_unload(pci, |session, unload| {
        release(pci, guard, session, unload, graphics_failed)
    });
    keep_if_held(pci, gr);
    result
}

/// Logs what the library's stop did not do as it should.
fn log_failed_stop(pci: *mut c_void, result: Result<(), Error>) {
    let Err(error) = result else {
        return;
    };
    let what = match error {
        Error::Voltage => {
            c"gp100_signed_gr: a voltage register CHANGED while the card was open; shut the machine down"
        }
        Error::Unreadable => {
            c"gp100_signed_gr: a voltage register did not read when the card was released"
        }
        _ => c"gp100_signed_gr: the graphics engine was not released cleanly",
    };
    log(pci, what, error.errno());
}

/// The last part of [`retire`]. When the first try fails and the second one of [`finish`] leaves
/// nothing behind, the release worked: the next open is as good as any other.
#[inline(never)]
fn release<H: Host>(
    pci: *mut c_void,
    host: &mut H,
    session: &mut Session,
    unload: Option<AcrImage<'_>>,
    graphics_failed: bool,
) -> Result<(), i32> {
    let result = if graphics_failed {
        secure_boot::stop_after_failure(host, session, unload)
    } else {
        secure_boot::stop(host, session, unload)
    };
    log_failed_stop(pci, result);
    finish(pci, host, session, unload);
    match (result, Stop::of(session)) {
        (Err(error), Some(_)) => Err(error.errno()),
        (Err(_), None) => {
            log(pci, c"gp100_signed_gr: the second try put everything back", 0);
            Ok(())
        }
        (Ok(()), _) => Ok(()),
    }
}

const NO_ACCESS: &CStr =
    c"gp100_signed_gr: no access to the registers, the region was not released";

/// The registers cannot be locked, so [`retire`] cannot run: the region stays protected, and the
/// PMU's firmware runs on with nobody to compare the voltage. [`KEPT`] gets the session.
pub(super) fn not_released(pci: *mut c_void, gr: SignedGr, error: i32) {
    log(pci, NO_ACCESS, error);
    log_protected(pci);
    log(pci, PMU_RUNS.0, PMU_RUNS.1);
    refuse(pci, Stop::Restore);
    keep_if_held(pci, gr);
}

#[cfg(test)]
#[path = "gp100_signed_gr_tests.rs"]
pub(crate) mod tests;
