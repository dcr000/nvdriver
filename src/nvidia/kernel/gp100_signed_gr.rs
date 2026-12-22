//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] runs `nv_rs_core::gpu::gp100_secure_boot` with the files of linux-firmware's
//! `nvidia/gp100`: the high-secure ACR on the PMU loads FECS and GPCCS out of a protected region of
//! video memory. [`retire`] releases that region again, without which no other driver can start the
//! card.
use crate::{
    devinit_bringup::HeapBuf,
    firmware_pack::{request_cstr, FirmwareFile},
    ga10x_gsp::Heap,
    gpu::LockedGpuRegisters,
    pmu_bringup::RegsGoldenIo,
};
use core::ffi::{c_void, CStr};
use nv_rs_core::gpu::{
    gp100_acr::AcrFirmware,
    gp100_gr_init::{self, Topology},
    gp100_secure_boot::{self as secure_boot, ContextSizes, Error, Host, Images, Layout, Session},
    gp100_wpr::{self, GraphicsFirmware, REGION_BYTES},
    gr_golden::GoldenRegions,
};

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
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
    c"nvidia/gp100/acr/ucode_unload.bin",
    c"nvidia/gp100/gr/sw_nonctx.bin",
    c"nvidia/gp100/gr/sw_ctx.bin",
    c"nvidia/gp100/gr/sw_bundle_init.bin",
    c"nvidia/gp100/gr/sw_method_init.bin",
];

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

/// The firmware files of one start. Holding them needs no register access.
pub(super) struct Firmware {
    state: Heap<State>,
}

/// FECS and GPCCS run, their context sizes are read, and the region is held until [`retire`].
#[must_use = "the region stays protected until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    unload_image: HeapBuf,
    state: Heap<State>,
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
        let files = &self.state.as_ref().files;
        let mut regions = self.topology().regions();
        regions.sw_ctx_load = files[SW_CTX].bytes();
        regions.sw_bundle_init = files[SW_BUNDLE_INIT].bytes();
        regions.sw_method_init = files[SW_METHOD_INIT].bytes();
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

/// Requests every firmware file, so that a missing one fails the open before any register write.
/// # Safety
/// `pci` is the live adapter token of the calling owner, which is in sleepable process context
/// without spinlocks held.
#[inline(never)]
pub(super) unsafe fn request(pci: *mut c_void) -> Result<Firmware, i32> {
    // SAFETY: all-zero is a valid `State`: empty files, integers and false.
    let mut state = unsafe { Heap::<State>::zeroed() }.ok_or(-12)?;
    for (index, (file, name)) in state.get().files.iter_mut().zip(&FILES).enumerate() {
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
    Ok(Firmware { state })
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
    let mut region = HeapBuf::alloc(REGION_BYTES as usize).ok_or(-12)?;
    gp100_wpr::compose(
        &graphics_firmware(files, FECS_BL),
        &graphics_firmware(files, GPCCS_BL),
        layout.wpr(),
        region.as_mut_slice(),
    )
    .map_err(|_| -22)?;
    Ok(region)
}

#[inline(never)]
fn prepare(
    files: &[FirmwareFile],
    layout: Layout,
    debug: bool,
    load: &AcrFirmware<'_>,
    unload: &AcrFirmware<'_>,
) -> Result<Buffers, (Prepare, i32)> {
    if !gp100_gr_init::sw_nonctx_ok(files[SW_NONCTX].bytes()) {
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
        region: region_image(files, layout).map_err(|error| (Prepare::RegionImage, error))?,
        tables: image(Prepare::PageTables, layout.table_bytes(), &|buffer| {
            layout.page_tables(buffer).is_ok()
        })?,
        load: image(Prepare::LoadImage, load.image_size(), &|buffer| {
            load.load_image(layout.wpr(), debug, buffer).is_ok()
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
    vram_bytes: u64,
) -> Result<SignedGr, i32> {
    let pci = guard.pci_token();
    let Firmware { mut state } = firmware;
    let failed = |(step, error): (Prepare, i32)| note_failure(pci, step as u32, error);
    let State {
        files,
        session,
        topology,
        sizes,
    } = state.get();
    let bootloader = files[ACR_BL].bytes();
    let load = AcrFirmware::parse(files[ACR_LOAD].bytes(), bootloader)
        .map_err(|_| failed((Prepare::LoadFirmware, -22)))?;
    let unload = AcrFirmware::parse(files[ACR_UNLOAD].bytes(), bootloader)
        .map_err(|_| failed((Prepare::UnloadFirmware, -22)))?;
    let layout = Layout::new(vram_bytes).ok_or_else(|| failed((Prepare::VideoMemory, -28)))?;
    let debug = secure_boot::pmu_debug(guard)
        .map_err(|error| failed((Prepare::DebugFuse, error.errno())))?;
    let buffers = prepare(files, layout, debug, &load, &unload).map_err(failed)?;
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
    let sw_nonctx = files[SW_NONCTX].bytes();
    let started = secure_boot::start(guard, session, layout, &images, None, |guard| {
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
            _ => c"gp100_signed_gr: FECS and GPCCS did not start, see bringup notes 4c47033x",
        };
        log(pci, what, error.errno());
        warn_if_protected(pci, session);
        error.errno()
    })?;
    let ctx_size = sizes.main;
    Ok(SignedGr {
        ctx_size,
        unload_image: buffers.unload,
        state,
    })
}

/// Stops the falcons and releases the region. The caller has stopped every channel. No error
/// returns before the falcons are stopped.
#[inline(never)]
pub(super) fn retire(guard: &mut LockedGpuRegisters, gr: SignedGr) -> Result<(), i32> {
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
    secure_boot::stop(guard, session, unload).map_err(|error| {
        let what = c"gp100_signed_gr: the graphics engine was not released cleanly";
        log(guard.pci_token(), what, error.errno());
        warn_if_protected(guard.pci_token(), session);
        error.errno()
    })
}
