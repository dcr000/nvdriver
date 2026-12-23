//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] runs `nv_rs_core::gpu::gp100_secure_boot`: the high-secure ACR on the PMU protects a
//! region of video memory that holds FECS's and GPCCS's firmware, and they are loaded out of it.
//! [`retire`] releases that region again, without which no other driver can start the card.
//!
//! The firmware is that of driver 580.178.04 in `gp100.fw` ([`Records`]). Two files still come from
//! linux-firmware's `nvidia/gp100`: the ACR's bootloader and its unload image. With the parameter
//! `gp100_signed_gr_linux_fw` everything comes from there ([`Route::LinuxFirmware`]).
use crate::{
    devinit_bringup::HeapBuf,
    firmware_pack::{request_cstr, FirmwareFile, LoadedPack},
    ga10x_gsp::Heap,
    gpu::{GpuLease, LockedGpuRegisters},
    pmu_bringup::RegsGoldenIo,
};
use core::{
    ffi::{c_void, CStr},
    mem::MaybeUninit,
};
use nv_rs_core::gpu::{
    firmware_pack::Pack,
    firmware_unpack::{self, Workspace},
    gp100_acr::{AcrFirmware, LoadRecords},
    gp100_gr_init::{self, Topology},
    gp100_secure_boot::{
        self as secure_boot, ContextSizes, Error, Host, Images, Layout, PmuFirmware, Session,
    },
    gp100_wpr::{self, GraphicsFirmware},
    gr_golden::GoldenRegions,
    gr_netlist::{self, Netlist},
    pmu_fbq::Transport,
    registers::RegisterIo,
    wpr_blob::{self, Composed, Gp100Inputs, Placed},
};

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
    fn nv_rs_gp100_signed_gr_linux_fw() -> bool;
    fn nv_rs_gp100_check_stopped(pci: *mut c_void) -> i32;
    fn nv_rs_gp100_stop_for_good();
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

/// Where the firmware comes from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Route {
    /// `gp100.fw`: the ACR protects the region, and the PMU's own firmware loads the falcons.
    Driver580,
    /// `nvidia/gp100`: the ACR loads the falcons itself.
    LinuxFirmware,
}

impl Route {
    fn selected() -> Self {
        // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
        if unsafe { nv_rs_gp100_signed_gr_linux_fw() } {
            Self::LinuxFirmware
        } else {
            Self::Driver580
        }
    }

    /// Whether this route needs file `index` of [`FILES`].
    fn needs(self, index: usize) -> bool {
        self == Self::LinuxFirmware || matches!(index, ACR_BL | ACR_UNLOAD)
    }
}

const FECS_BL: usize = 0;
const GPCCS_BL: usize = 4;
const ACR_BL: usize = 8;
const ACR_LOAD: usize = 9;
const ACR_UNLOAD: usize = 10;
const SW_NONCTX: usize = 11;
const SW_CTX: usize = 12;
const SW_BUNDLE_INIT: usize = 13;
const SW_METHOD_INIT: usize = 14;
const FILES: [&CStr; 15] = [
    c"nvidia/gp100/gr/fecs_bl.bin",
    c"nvidia/gp100/gr/fecs_inst.bin",
    c"nvidia/gp100/gr/fecs_data.bin",
    c"nvidia/gp100/gr/fecs_sig.bin",
    c"nvidia/gp100/gr/gpccs_bl.bin",
    c"nvidia/gp100/gr/gpccs_inst.bin",
    c"nvidia/gp100/gr/gpccs_data.bin",
    c"nvidia/gp100/gr/gpccs_sig.bin",
    c"nvidia/gp100/acr/bl.bin",
    c"nvidia/gp100/acr/ucode_load.bin",
    // Releases the region of the 580.178.04 images too: stock divergence SD-61.
    c"nvidia/gp100/acr/ucode_unload.bin",
    c"nvidia/gp100/gr/sw_nonctx.bin",
    c"nvidia/gp100/gr/sw_ctx.bin",
    c"nvidia/gp100/gr/sw_bundle_init.bin",
    c"nvidia/gp100/gr/sw_method_init.bin",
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

/// Whether the start may run on the board with PCI device id `device`. On any other one it says so in
/// the log, and the caller takes the path of the parameter's value 0.
pub(super) fn board_tested(pci: *mut c_void, device: u16) -> bool {
    let tested = secure_boot::board_tested(device);
    if !tested {
        let what = c"gp100_signed_gr: not tested on this board, starting without it";
        log(pci, what, -95);
    }
    tested
}

/// The firmware of one start. Holding it needs no register access.
pub(super) struct Firmware {
    state: Heap<State>,
    /// Decoded from `gp100.fw`; `None` on [`Route::LinuxFirmware`].
    records: Option<Records>,
}

/// FECS and GPCCS run, their context sizes are read, and the region is held until [`retire`].
#[must_use = "the region stays protected until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    unload_image: HeapBuf,
    state: Heap<State>,
    records: Option<Records>,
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
        if let Some(records) = &self.records {
            regions.sw_ctx_load = records.list(REGION_CTX);
            regions.sw_bundle_init = records.list(REGION_BUNDLE_INIT);
            regions.sw_method_init = records.list(REGION_METHOD_INIT);
        } else {
            let files = &self.state.as_ref().files;
            regions.sw_ctx_load = files[SW_CTX].bytes();
            regions.sw_bundle_init = files[SW_BUNDLE_INIT].bytes();
            regions.sw_method_init = files[SW_METHOD_INIT].bytes();
        }
        regions
    }

    pub(super) fn zcull_size(&self) -> u32 {
        self.state.as_ref().sizes.zcull
    }

    pub(super) fn pm_size(&self) -> u32 {
        self.state.as_ref().sizes.pm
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

/// The region outlives the driver when its unload fails.
fn warn_if_protected(pci: *mut c_void, session: &Session) {
    if session.still_protected() {
        let what = c"gp100_signed_gr: a video memory region is STILL PROTECTED; cut the machine's power before NVIDIA's driver is loaded";
        log(pci, what, Error::Protected.errno());
    }
}

/// Refuses every later open of a GP100 when the PMU's firmware must not run again.
fn stop_if_distrusted(pci: *mut c_void, session: &Session) {
    if session.distrusted() {
        // SAFETY: no argument; it sets a flag that nothing clears.
        unsafe { nv_rs_gp100_stop_for_good() };
        let what = c"gp100_signed_gr: STOPPED, every later open of a P100 is refused until the module is loaded again; look at the card first";
        log(pci, what, -5);
    }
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
    let route = Route::selected();
    let records = match route {
        Route::Driver580 => Some(decode_pack(pci, pack)?),
        Route::LinuxFirmware => None,
    };
    // SAFETY: all-zero is a valid `State`: empty files, integers and false.
    let mut state = unsafe { Heap::<State>::zeroed() }.ok_or(-12)?;
    let files = state.get().files.iter_mut().zip(&FILES).enumerate();
    for (index, (file, name)) in files.filter(|&(index, _)| route.needs(index)) {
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

fn graphics_firmware(files: &[FirmwareFile], first: usize) -> GraphicsFirmware<'_> {
    GraphicsFirmware {
        bootloader: files[first].bytes(),
        instructions: files[first + 1].bytes(),
        data: files[first + 2].bytes(),
        signature: files[first + 3].bytes(),
    }
}

#[inline(never)]
fn region_image(files: &[FirmwareFile], layout: Layout) -> Result<HeapBuf, i32> {
    let mut region = HeapBuf::alloc(layout.region_bytes() as usize).ok_or(-12)?;
    gp100_wpr::compose(
        &graphics_firmware(files, FECS_BL),
        &graphics_firmware(files, GPCCS_BL),
        layout.wpr(),
        region.as_mut_slice(),
    )
    .map_err(|_| -22)?;
    Ok(region)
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
            let client: Option<Placed> = core::hint::black_box(None);
            (&raw mut (*composed).clients[index]).write(client);
        }
        Heap::from_raw(storage.into_raw().cast())
    }
}

/// The region of the 580 images: GPCCS, FECS and the PMU's firmware.
#[inline(never)]
fn pmu_region_image(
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
    let mut region = HeapBuf::alloc(layout.region_bytes() as usize).ok_or(-12)?;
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
    if composed.count != 3 || composed.total_bytes > layout.region_bytes() {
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
    route_region: impl FnOnce() -> Result<HeapBuf, i32>,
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
        region: route_region().map_err(|error| (Prepare::RegionImage, error))?,
        tables: image(Prepare::PageTables, layout.table_bytes(), &|buffer| {
            layout.page_tables(buffer).is_ok()
        })?,
        load: image(Prepare::LoadImage, load.image_size(), &|buffer| {
            let (wpr, bytes) = (layout.wpr(), layout.region_bytes());
            match layout.shadow() {
                Some(shadow) => load.load_image_with_shadow(shadow, wpr, bytes, debug, buffer),
                None => load.load_image(wpr, debug, buffer),
            }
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
    // Another card may have stopped it since this open began.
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
    let load = match &records {
        Some(records) => AcrFirmware::from_records(&records.acr(), bootloader),
        None => AcrFirmware::parse(files[ACR_LOAD].bytes(), bootloader),
    }
    .map_err(|_| failed((Prepare::LoadFirmware, -22)))?;
    let unload = AcrFirmware::parse(files[ACR_UNLOAD].bytes(), bootloader)
        .map_err(|_| failed((Prepare::UnloadFirmware, -22)))?;
    let layout = match &records {
        Some(_) => Layout::with_pmu_firmware(vram_bytes),
        None => Layout::new(vram_bytes),
    }
    .ok_or_else(|| failed((Prepare::VideoMemory, -28)))?;
    let debug = secure_boot::pmu_debug(guard)
        .map_err(|error| failed((Prepare::DebugFuse, error.errno())))?;
    let sw_nonctx = match &records {
        Some(records) => records.list(REGION_NONCTX),
        None => files[SW_NONCTX].bytes(),
    };
    let region = || match &records {
        Some(_) => {
            let pack = pack.and_then(|pack| pack.pack().ok()).ok_or(-22)?;
            let hwcfg = RegisterIo::read32(&mut *guard, PMU_HWCFG).map_err(|_| -5)?;
            pmu_region_image(&pack, layout, debug, hwcfg)
        }
        None => region_image(files, layout),
    };
    let buffers = prepare(region, sw_nonctx, layout, debug, &load, &unload).map_err(failed)?;
    let mut transport = None;
    let pmu = match &records {
        Some(_) => {
            let boot_vector = secure_boot::boot_vector(buffers.region.as_slice());
            let boot_vector = boot_vector.ok_or_else(|| failed((Prepare::PmuFirmware, -22)))?;
            let storage = new_transport().ok_or_else(|| failed((Prepare::PmuFirmware, -12)))?;
            // SAFETY: `new_transport` has written it.
            let transport = unsafe { transport.insert(storage).get().assume_init_mut() };
            Some(PmuFirmware {
                boot_vector,
                transport,
            })
        }
        None => None,
    };
    let images = Images {
        region: buffers.region.as_slice(),
        tables: buffers.tables.as_slice(),
        load: buffers.load.as_slice(),
        load_firmware: &load,
        unload: secure_boot::Unload {
            image: buffers.unload.as_slice(),
            firmware: &unload,
        },
    };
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
            Error::PmuFirmware => {
                c"gp100_signed_gr: the PMU firmware did not answer as expected and was stopped, see bringup notes 4c47037x and 4c47038x"
            }
            _ => c"gp100_signed_gr: FECS and GPCCS did not start, see bringup notes 4c47033x",
        };
        log(pci, what, error.errno());
        stop_if_distrusted(pci, session);
        warn_if_protected(pci, session);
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
/// change stops the PMU's firmware and refuses every later open. What is open runs on, so that a
/// program can end and the card can be released.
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
        let what = c"gp100_signed_gr: a voltage register CHANGED while the card was in use, the PMU was stopped; end every program and shut the machine down";
        log(guard.pci_token(), what, error.errno());
        stop_if_distrusted(guard.pci_token(), session);
    }
}

/// Stops the falcons and releases the region. The caller has stopped every channel. No error
/// returns before the falcons are stopped. `activated` is whether the runtime came up after the start;
/// if it did not, the PMU's firmware is not started again.
#[inline(never)]
pub(super) fn retire(
    guard: &mut LockedGpuRegisters,
    gr: SignedGr,
    activated: bool,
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
    let unload = firmware.as_ref().map(|firmware| secure_boot::Unload {
        image: unload_image.as_slice(),
        firmware,
    });
    let result = if activated {
        secure_boot::stop(guard, session, unload)
    } else {
        secure_boot::stop_after_failure(guard, session, unload)
    };
    if let Err(error) = result {
        let what = match error {
            Error::Voltage => {
                c"gp100_signed_gr: a voltage register CHANGED while the card was open; shut the machine down"
            }
            _ => c"gp100_signed_gr: the graphics engine was not released cleanly",
        };
        log(guard.pci_token(), what, error.errno());
        warn_if_protected(guard.pci_token(), session);
    }
    stop_if_distrusted(guard.pci_token(), session);
    result.map_err(Error::errno)
}
