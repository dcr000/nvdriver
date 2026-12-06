//! GP100 secure boot: the gm200-style ACR on the PMU (Linux v6.8 Nouveau nv130_chipset: gm200_acr,
//! gm200_pmu, no SEC2). With no LS PMU firmware the HS ACR loads FECS and GPCCS out of the WPR
//! itself; the host only starts them. Child module of `gp107_firmware`, whose transaction,
//! aperture and Falcon helpers it reuses.
use core::ffi::c_void;

use nv_rs_core::gpu::{gm200_wpr, gp107_acr::AcrFirmware};

use super::gp100_file;
use super::{
    check_image, engine_pmc_mask, masked_write, nv_rs_bringup_note, nv_rs_os_busy_us,
    run_falcon_bootloader, stage_falcon_bootloader, start_graphics_falcons,
    verify_context_transfer, wpr_bounds, write_image, AcrState, Aperture, Graphics, ImageBuffer,
    LoadUcode, PascalGraphics, PreparedFirmware, ScratchChannel, ScratchLayout, FECS, GPCCS,
    PMC_ENABLE, PMC_ENABLE_FIFO, PMU, REGION_BYTES, WPR_INDEX,
};
use crate::{firmware_pack::FirmwareBytes, gpu::LockedGpuRegisters};

/// Opt-in PMU RTOS stage 1 (module parameter `gp100_pmu_rtos`).
#[path = "gp100_pmu.rs"]
pub(super) mod rtos;

/// The always-on voltage guard of the PMU RTOS (`rtos`).
#[path = "gp100_guard.rs"]
pub(super) mod guard;

/// NV_PMC_ENABLE bit of the GP100 PMU (Nouveau gk104_mc_reset: PMU = bit 13).
pub(super) const PMC_ENABLE_PMU: u32 = 1 << 13;
/// Bytes between the ACR code address and its instance block.
const CODE_BYTES: usize = super::ACR_CODE_BYTES;

/// Bring-up notes of the GP100 path. The codes are those of the first working GP100 series, so
/// results stay comparable between runs.
pub(crate) mod note {
    /// PMU debug fuse word (PMU + 0xc08); bit 20 selects the debug ACR signature.
    pub const PMU_DEBUG: u32 = 0x4c47_0300;
    /// The firmware request or parse step that failed (see `prepare`), then the errno.
    pub const PREPARE_STEP: u32 = 0x4c47_0301;
    pub const PREPARE_ERROR: u32 = 0x4c47_0302;
    /// Highest PMU ACR-load stage reached: 1 PMU reset, 2 instance bound, 3 boot loader staged,
    /// 4 HS ACR halted with MAILBOX0 0, 5 WPR1 matches the requested region.
    pub const LOAD_STAGE: u32 = 0x4c47_0310;
    /// On failure: the stage that failed, then the errno.
    pub const LOAD_FAILED_STAGE: u32 = 0x4c47_0311;
    pub const LOAD_ERROR: u32 = 0x4c47_0312;
    /// The requested WPR region, start and end >> 16.
    pub const WPR_START: u32 = 0x4c47_0313;
    pub const WPR_END: u32 = 0x4c47_0314;
    /// WPR1 as read back after the load: start >> 16, limit >> 16 (limit + 0x20000 = end).
    pub const WPR_READ_START: u32 = 0x4c47_0315;
    pub const WPR_READ_LIMIT: u32 = 0x4c47_0316;
    /// Teardown: result of the PMU ACR unload (0 or errno).
    pub const UNLOAD_RESULT: u32 = 0x4c47_0317;
    /// FECS/GPCCS start after the ACR: 1 = started (FECS MB0 bit 0 follows in 0x4c470046).
    pub const FALCONS_STARTED: u32 = 0x4c47_0318;
    /// Failure readouts (`readouts`).
    pub const READOUT_BASE: u32 = 0x4c47_0320;
    /// Graphics bring-up stage about to run: 0 parse ACR image, 1 locate scratch channel,
    /// 2 GR/FIFO reset pulse, 3 enable engines, 4 stage channel memory, 5 MMU fault buffers,
    /// 6 BAR1/USERD bind + verify, 7 publish runlist, 8 non-context GR init, 9 PMU ACR load
    /// (0x4c470310 sub-stages), 10 start GPCCS/FECS. On failure: stage, then errno.
    pub const GRAPHICS_STAGE: u32 = 0x4c47_0330;
    pub const GRAPHICS_FAILED_STAGE: u32 = 0x4c47_0331;
    pub const GRAPHICS_ERROR: u32 = 0x4c47_0332;
    /// PCI BAR1 size in MiB and the aperture the scratch channel uses (MiB).
    pub const BAR1_MIB: u32 = 0x4c47_0333;
    pub const BAR1_USED_MIB: u32 = 0x4c47_0334;
}

/// One snapshot of the registers that tell how far a GP100 secure boot got. Codes:
/// 0x320 PMU CPUCTL, 0x321 PMU MAILBOX0, 0x322 PMU MAILBOX1, 0x323 PMU SCTL, 0x324 WPR1 start raw,
/// 0x325 WPR1 limit raw, 0x326 GR GPC config 0x409604, 0x327 FECS CPUCTL, 0x328 FECS SCTL,
/// 0x329 GPCCS CPUCTL, 0x32a GPCCS SCTL, 0x32b FECS MAILBOX0, 0x32c NV_PMC_ENABLE, 0x32d PMU DMACTL.
#[inline(never)]
pub(super) fn readouts(guard: &mut LockedGpuRegisters) {
    let pci = guard.pci_token();
    let note = |index: u32, value: u32| unsafe {
        nv_rs_bringup_note(pci, note::READOUT_BASE + index, value)
    };
    for (index, register) in [
        (0, PMU + 0x100),
        (1, PMU + 0x040),
        (2, PMU + 0x044),
        (3, PMU + 0x240),
    ] {
        note(index, guard.read(register).unwrap_or(u32::MAX));
    }
    let selector = guard.read(WPR_INDEX).unwrap_or(0) & 0xf;
    for (index, select) in [(4, 2), (5, 3)] {
        let value = guard
            .write(WPR_INDEX, select)
            .and_then(|()| guard.read(WPR_INDEX));
        note(index, value.unwrap_or(u32::MAX));
    }
    let _ = guard.write(WPR_INDEX, selector);
    for (index, register) in [
        (6, 0x409604),
        (7, FECS + 0x100),
        (8, FECS + 0x240),
        (9, GPCCS + 0x100),
        (10, GPCCS + 0x240),
        (11, FECS + 0x800),
        (12, PMC_ENABLE),
        (13, PMU + 0x10c),
    ] {
        note(index, guard.read(register).unwrap_or(u32::MAX));
    }
}

/// Nouveau gm200_flcn_disable + gm200_flcn_enable for the GP100 PMU (gm200_pmu_flcn: reset_pmc,
/// no reset_eng): stop the falcon, clear its interrupts, cycle its NV_PMC_ENABLE bit, wait for
/// IMEM/DMEM scrubbing, hand it the chip id. The PMU arrives with the stale state of the previous
/// driver (CPUCTL, SCTL and MAILBOX0 left by its ACR unload).
#[inline(never)]
pub(crate) fn reset_pmu(guard: &mut LockedGpuRegisters) -> Result<(), i32> {
    masked_write(guard, PMU + 0x048, 3, 0)?;
    guard.write(PMU + 0x014, u32::MAX)?;
    masked_write(guard, PMC_ENABLE, PMC_ENABLE_PMU, 0)?;
    let _ = guard.read(PMC_ENABLE)?;
    masked_write(guard, PMC_ENABLE, PMC_ENABLE_PMU, PMC_ENABLE_PMU)?;
    let _ = guard.read(PMC_ENABLE)?;
    // gm200_flcn_reset_wait_mem_scrubbing: a no-op mask of MAILBOX0, then 10 ms for DMACTL[2:1].
    masked_write(guard, PMU + 0x040, 0, 0)?;
    let mut scrubbed = false;
    for _ in 0..1000 {
        if guard.read(PMU + 0x10c)? & 6 == 0 {
            scrubbed = true;
            break;
        }
        unsafe { nv_rs_os_busy_us(10) };
    }
    if !scrubbed {
        return Err(-110);
    }
    let boot0 = guard.read(0)?;
    guard.write(PMU + 0x084, boot0)
}

/// gm200_pmu_flcn_bind_stat: the PMU reports its context-bind state through ICD register 0x30e
/// (write 0x200, read 0x20c), not through 0x0dc as the GP102 PMU does.
fn bind_state(guard: &mut LockedGpuRegisters) -> Result<u32, i32> {
    guard.write(PMU + 0x200, 0x0000_030e)?;
    Ok((guard.read(PMU + 0x20c)? >> 12) & 7)
}

fn wait_bind(guard: &mut LockedGpuRegisters, state: u32) -> Result<(), i32> {
    for _ in 0..1000 {
        if bind_state(guard)? == state {
            return Ok(());
        }
        unsafe { nv_rs_os_busy_us(10) };
    }
    Err(-110)
}

/// gm200_flcn_fw_load's bind part with gm200_pmu_flcn_bind_inst / gm200_pmu_flcn_bind_stat.
#[inline(never)]
fn bind_pmu_instance(guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
    masked_write(guard, PMU + 0x048, 1, 1)?;
    for (offset, value) in [(0xe00, 4), (0xe04, 0), (0xe08, 4), (0xe0c, 5), (0xe10, 6)] {
        guard.write(PMU + offset, value)?;
    }
    masked_write(guard, PMU + 0x090, 1 << 16, 1 << 16)?;
    guard.write(PMU + 0x480, (1 << 30) | (instance >> 12) as u32)?;
    wait_bind(guard, 5)?;
    masked_write(guard, PMU + 0x004, 8, 8)?;
    masked_write(guard, PMU + 0x058, 2, 2)?;
    wait_bind(guard, 0)
}

/// What the GP100 ACR load needs once GR has been reset and initialised: the parsed HS image
/// (already written at the code address, mapped at CODE_VA by `instance`) and the WPR region.
pub(super) struct Load<'a> {
    pub(super) acr: &'a AcrFirmware<'a>,
    pub(super) instance: u64,
    pub(super) wpr_start: u64,
    pub(super) wpr_end: u64,
}

/// Nouveau nvkm_acr_load for gm200_acr: boot the HS ACR on the PMU (gm200_acr_load_fwif:
/// NVKM_ACR_HSF_PMU, MAILBOX0 0 expected, interrupt clear 0x10), then gm200_acr_wpr_check. With no
/// LS RTOS the ACR itself has copied FECS and GPCCS out of the WPR (nvkm_acr_bootstrap_falcons ->
/// nvkm_acr_reload). Sets `started` before the falcon runs so rollback always unloads; the PMU
/// is already marked touched by `stage`.
#[inline(never)]
pub(super) fn load_acr(
    guard: &mut LockedGpuRegisters,
    load: &Load<'_>,
    started: &mut bool,
) -> Result<(), i32> {
    let pci = guard.pci_token();
    let stage = |value: u32| unsafe { nv_rs_bringup_note(pci, note::LOAD_STAGE, value) };
    unsafe {
        nv_rs_bringup_note(pci, note::WPR_START, (load.wpr_start >> 16) as u32);
        nv_rs_bringup_note(pci, note::WPR_END, (load.wpr_end >> 16) as u32);
    }
    let mut reached = 0;
    let result = (|| {
        reset_pmu(guard)?;
        reached = 1;
        stage(1);
        bind_pmu_instance(guard, load.instance)?;
        reached = 2;
        stage(2);
        stage_falcon_bootloader(guard, PMU, load.acr)?;
        reached = 3;
        stage(3);
        *started = true;
        run_falcon_bootloader(guard, PMU, load.acr.boot_address, 0)?;
        reached = 4;
        stage(4);
        let [(lo, hi), _] = wpr_bounds(guard)?;
        unsafe {
            nv_rs_bringup_note(pci, note::WPR_READ_START, (lo >> 16) as u32);
            nv_rs_bringup_note(pci, note::WPR_READ_LIMIT, (hi >> 16) as u32);
        }
        // gm200_acr_wpr_check: start = WPR1 lo, limit = WPR1 hi + 0x20000.
        if lo != load.wpr_start || hi.checked_add(0x20000) != Some(load.wpr_end) {
            return Err(-5);
        }
        reached = 5;
        stage(5);
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0034, (lo >> 16) as u32) };
        Ok(())
    })();
    if let Err(error) = result {
        unsafe {
            nv_rs_bringup_note(pci, note::LOAD_FAILED_STAGE, reached + 1);
            nv_rs_bringup_note(pci, note::LOAD_ERROR, error as u32);
        }
        readouts(guard);
    }
    result
}

/// GP100 FECS/GPCCS start after the ACR (gf100_gr_init_ctxctl_ext), with the readouts on failure.
#[inline(never)]
pub(super) fn start_falcons(guard: &mut LockedGpuRegisters) -> Result<usize, i32> {
    unsafe { nv_rs_bringup_note(guard.pci_token(), note::FALCONS_STARTED, 1) };
    let result = start_graphics_falcons(guard);
    if result.is_err() {
        readouts(guard);
    }
    result
}

fn step(pci: *mut c_void, stage: u32) {
    unsafe { nv_rs_bringup_note(pci, note::GRAPHICS_STAGE, stage) };
}

fn failed(pci: *mut c_void, stage: u32) -> impl Fn(i32) -> i32 {
    move |error| {
        unsafe {
            nv_rs_bringup_note(pci, note::GRAPHICS_FAILED_STAGE, stage);
            nv_rs_bringup_note(pci, note::GRAPHICS_ERROR, error as u32);
        }
        error
    }
}

/// GP100 graphics bring-up, first half (stages 1-7): the GP107 sequence of `start_graphics` up to
/// the published scratch runlist, with a stage note before each step and the failing stage plus
/// errno after it.
#[inline(never)]
fn stage_channel(
    aperture: &mut Aperture<'_>,
    scratch: u64,
    state: &mut AcrState,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    step(pci, 1);
    let channel = ScratchChannel::locate(aperture.guard, scratch, ScratchLayout::Gp100)
        .map_err(failed(pci, 1))?;
    step(pci, 2);
    let graphics_mask = engine_pmc_mask(aperture.guard, 0).map_err(failed(pci, 2))?;
    // The idle check in locate precedes the Pascal GR and FIFO reset.
    let mask = graphics_mask | PMC_ENABLE_FIFO;
    state.graphics_state = Some(mask);
    masked_write(aperture.guard, PMC_ENABLE, mask, 0).map_err(failed(pci, 2))?;
    let _ = aperture.guard.read(PMC_ENABLE)?;
    unsafe { nv_rs_os_busy_us(2) };
    masked_write(aperture.guard, PMC_ENABLE, mask, mask).map_err(failed(pci, 2))?;
    let _ = aperture.guard.read(PMC_ENABLE)?;
    unsafe { nv_rs_os_busy_us(2) };
    // NVIDIA's Pascal bring-up enables the controllers before publishing runlists.
    step(pci, 3);
    aperture
        .guard
        .write(PMC_ENABLE, u32::MAX)
        .map_err(failed(pci, 3))?;
    let enabled = aperture.guard.read(PMC_ENABLE).map_err(failed(pci, 3))?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0152, enabled) };
    step(pci, 4);
    channel
        .stage(aperture, ScratchLayout::Gp100)
        .map_err(failed(pci, 4))?;
    state.channel = Some(channel);
    let channel = state.channel.as_ref().ok_or(-5)?;
    step(pci, 5);
    channel
        .configure_mmu(aperture.guard)
        .map_err(failed(pci, 5))?;
    step(pci, 6);
    channel
        .bind_userd_bar(aperture, ScratchLayout::Gp100)
        .map_err(failed(pci, 6))?;
    step(pci, 7);
    channel.publish(aperture.guard).map_err(failed(pci, 7))
}

/// GP100 graphics bring-up: stages 1-7 (`stage_channel`), 8 non-context GR init, then the PMU ACR
/// load (9), which loads FECS/GPCCS and therefore runs only after the GR reset, and the FECS/GPCCS
/// start (10); then the same context save/reuse self-test as GP107. With the opt-in PMU RTOS the
/// PWM watchdog is armed before the ACR and the RTOS starts right after it (`rtos::Rtos`).
#[inline(never)]
pub(super) fn start_graphics(
    aperture: &mut Aperture<'_>,
    graphics: &PascalGraphics<'_>,
    scratch: u64,
    state: &mut AcrState,
    load: &Load<'_>,
    mut rtos: Option<&mut rtos::Rtos>,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    stage_channel(aperture, scratch, state)?;
    step(pci, 8);
    let (floorsweeping, pes_masks) = graphics
        .initialize(aperture.guard)
        .map_err(failed(pci, 8))?;
    state.floorsweeping = Some(floorsweeping);
    state.pes_masks = Some(pes_masks);
    // Opt-in (gp100_gating, default 0): NVIDIA's clock-gating words, after the GP100 graphics
    // init and before the context-switch firmware (report 40). The Tesla P100 starts here, not
    // in `gp107_firmware::start_graphics`.
    if let PascalGraphics::Gp100(_) = graphics {
        crate::gp100_gate::apply(aperture.guard);
    }
    step(pci, 9);
    if let Some(rtos) = rtos.as_deref_mut() {
        rtos.arm(aperture).map_err(failed(pci, 9))?;
    }
    load_acr(aperture.guard, load, &mut state.started).map_err(failed(pci, 9))?;
    if let Some(rtos) = rtos.as_deref_mut() {
        rtos.start(aperture, load.instance).map_err(failed(pci, 9))?;
    }
    step(pci, 10);
    if let Some(rtos) = rtos.as_deref_mut() {
        // gp100_pmu_rtos=2 only: the RTOS bootstraps the lazy GPCCS/FECS before they start.
        rtos.bootstrap_graphics(aperture).map_err(failed(pci, 10))?;
    }
    let main_bytes = start_falcons(aperture.guard).map_err(failed(pci, 10))?;
    let channel = state.channel.as_ref().ok_or(-5)?;
    state.golden_image = Some(verify_context_transfer(
        aperture, channel, main_bytes, graphics,
    )?);
    state.context_bytes = main_bytes;
    if let Some(rtos) = rtos {
        rtos.graphics_up(aperture.guard)?;
        // gp100_pmu_rtos=3 only: the stage 2 read-only queries.
        rtos.query_board(aperture)?;
        // gp100_pmu_rtos=4 only: the stage 3 step (gp100_pmu_step).
        rtos.replay_board(aperture)?;
    }
    Ok(())
}

/// GP100 write of the in-place WPR image (and its `mirror`), the ACR code and its page tables,
/// then proof that the PMU can bind and stage the unload boot loader before anything changes
/// protection state. The ACR itself runs later, after GR has been reset and initialised
/// (`start_graphics`), because it loads FECS/GPCCS and a GR reset would wipe them (Nouveau runs
/// it from gf100_gr_init_ctxctl_ext).
#[allow(clippy::too_many_arguments)]
#[inline(never)]
pub(super) fn stage(
    aperture: &mut Aperture<'_>,
    wpr: u64,
    code: u64,
    instance: u64,
    wpr_image: &ImageBuffer,
    firmware: &ImageBuffer,
    page_tables: &ImageBuffer,
    unload: &AcrFirmware<'_>,
    state: &mut AcrState,
    mirror: Option<u64>,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    state.touched_vram = true;
    for (address, image) in [
        (wpr, wpr_image.bytes()),
        (code, firmware.bytes()),
        (instance, page_tables.bytes()),
    ] {
        write_image(aperture, address, image)?;
        check_image(aperture, address, image)?;
    }
    // The PMU RTOS image is the 580 v1 WPR with a shadow copy: write it to the protected region
    // too, so it is in place whether the ACR copies from the shadow or not.
    if let Some(protected) = mirror {
        write_image(aperture, protected, wpr_image.bytes())?;
        check_image(aperture, protected, wpr_image.bytes())?;
    }
    state.touched_pmu = true;
    let staged = (|| {
        reset_pmu(aperture.guard)?;
        bind_pmu_instance(aperture.guard, instance)?;
        stage_falcon_bootloader(aperture.guard, PMU, unload)
    })();
    let reset = reset_pmu(aperture.guard);
    if staged.is_err() || reset.is_err() {
        readouts(aperture.guard);
    }
    reset.and(staged)?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0031, 1) };
    Ok(())
}

/// gm200_acr_unload_fwif: PMU, MAILBOX0 0 expected (GP102 expects 0x1d); the PMU reset is a
/// NV_PMC_ENABLE cycle (gm200_pmu_flcn has reset_pmc and no reset_eng). Notes the result.
#[inline(never)]
pub(super) fn unload_protection(
    aperture: &mut Aperture<'_>,
    code: u64,
    instance: u64,
    unload: &AcrFirmware<'_>,
    image: &[u8],
) -> Result<(), i32> {
    let status = (|| {
        write_image(aperture, code, image)?;
        check_image(aperture, code, image)?;
        reset_pmu(aperture.guard)?;
        bind_pmu_instance(aperture.guard, instance)?;
        stage_falcon_bootloader(aperture.guard, PMU, unload)?;
        run_falcon_bootloader(aperture.guard, PMU, unload.boot_address, 0)
    })();
    let result = reset_pmu(aperture.guard).and(status);
    let code = match result {
        Ok(()) => 0,
        Err(error) => error as u32,
    };
    unsafe { nv_rs_bringup_note(aperture.guard.pci_token(), note::UNLOAD_RESULT, code) };
    if result.is_err() {
        readouts(aperture.guard);
    }
    result
}

/// A WPR region holds nothing protected, by the test the load itself applies before it starts
/// (`ActiveAcrCycle::prepare` refuses `hi >= lo` unless both are zero): `hi < lo`, or both zero.
pub(crate) fn wpr_released((lo, hi): (u64, u64)) -> bool {
    hi < lo || (lo == 0 && hi == 0)
}

/// Reads the PMU debug fuse without touching the PMU. The PMU must already be out of reset in
/// NV_PMC_ENABLE (bit 13, Nouveau gk104_mc_reset); a warm card that NVIDIA's driver released has
/// it set.
pub(crate) fn pmu_debug_fuse(guard: &mut LockedGpuRegisters) -> Result<bool, i32> {
    let pci = guard.pci_token();
    let enabled = guard.read(PMC_ENABLE)?;
    if enabled & PMC_ENABLE_PMU == 0 {
        unsafe { nv_rs_bringup_note(pci, note::PMU_DEBUG, enabled) };
        return Err(-19);
    }
    let fuse = guard.read(PMU + 0xc08)?;
    unsafe { nv_rs_bringup_note(pci, note::PMU_DEBUG, fuse) };
    if fuse == u32::MAX || fuse & 0xfff0_0000 == 0xbad0_0000 {
        return Err(-5);
    }
    Ok(fuse & 0x0010_0000 != 0)
}

/// FECS/GPCCS from nvidia/gp100 composed into the v0 WPR image (`gm200_wpr`), kept out of line so
/// the eight firmware handles do not share a frame with the ACR images. On failure: the
/// `prepare` step (1, 2, 7 or 8) and the errno.
#[inline(never)]
unsafe fn compose_wpr(pci: *mut c_void, wpr_address: u64) -> Result<ImageBuffer, (u32, i32)> {
    unsafe {
        let fecs = Graphics::request(
            pci,
            [
                gp100_file!("gr/fecs_bl"),
                gp100_file!("gr/fecs_inst"),
                gp100_file!("gr/fecs_data"),
                gp100_file!("gr/fecs_sig"),
            ],
        )
        .map_err(|e| (1, e))?;
        let gpccs = Graphics::request(
            pci,
            [
                gp100_file!("gr/gpccs_bl"),
                gp100_file!("gr/gpccs_inst"),
                gp100_file!("gr/gpccs_data"),
                gp100_file!("gr/gpccs_sig"),
            ],
        )
        .map_err(|e| (2, e))?;
        let region =
            gm200_wpr::region_bytes(fecs.borrow(), gpccs.borrow()).map_err(|_| (7, -22))?;
        if region != REGION_BYTES {
            return Err((7, -27));
        }
        let mut shadow = ImageBuffer::allocate(region as usize).map_err(|e| (8, e))?;
        gm200_wpr::compose(
            fecs.borrow(),
            gpccs.borrow(),
            wpr_address,
            shadow.bytes_mut(),
        )
        .map_err(|_| (8, -22))?;
        Ok(shadow)
    }
}

/// GP100 firmware preparation: FECS/GPCCS and the gm200 ACR load/unload pair from nvidia/gp100
/// (Nouveau gm200_acr_load: acr/bl + acr/ucode_load, acr/bl + acr/ucode_unload; gm200_gr_load).
/// No SEC2 image and no separate unload boot loader exist for this chip. The WPR image is
/// written in place at `wpr_address` (gm200 has no shadow copy).
/// With `rtos_hwcfg` (the PMU HWCFG word, opt-in `gp100_pmu_rtos`) the 580 RTOS set instead
/// (`rtos::prepare`).
#[inline(never)]
pub(crate) unsafe fn prepare(
    pci: *mut c_void,
    wpr_address: u64,
    debug_device: bool,
    rtos_hwcfg: Option<u32>,
) -> Result<PreparedFirmware, i32> {
    if let Some(hwcfg) = rtos_hwcfg {
        return unsafe { rtos::prepare(pci, wpr_address, debug_device, hwcfg) };
    }
    let step = |step: u32, error: i32| {
        unsafe {
            nv_rs_bringup_note(pci, note::PREPARE_STEP, step);
            nv_rs_bringup_note(pci, note::PREPARE_ERROR, error as u32);
        }
        error
    };
    let shadow =
        unsafe { compose_wpr(pci, wpr_address) }.map_err(|(stage, error)| step(stage, error))?;
    unsafe {
        let load_boot =
            FirmwareBytes::request(pci, gp100_file!("acr/bl")).map_err(|e| step(3, e))?;
        let ucode =
            FirmwareBytes::request(pci, gp100_file!("acr/ucode_load")).map_err(|e| step(4, e))?;
        let unload =
            FirmwareBytes::request(pci, gp100_file!("acr/ucode_unload")).map_err(|e| step(5, e))?;
        let unload_boot =
            FirmwareBytes::request(pci, gp100_file!("acr/bl")).map_err(|e| step(6, e))?;
        let load_ucode = LoadUcode::Linux(ucode);
        let acr = load_ucode.parse(&load_boot).map_err(|e| step(9, e))?;
        super::validate_acr_dma(&acr).map_err(|e| step(9, e))?;
        let mut load = ImageBuffer::allocate(acr.image_size()).map_err(|e| step(10, e))?;
        acr.prepare_load_gm200(wpr_address, REGION_BYTES, debug_device, load.bytes_mut())
            .map_err(|_| step(10, -22))?;
        let recovery =
            AcrFirmware::parse(unload.bytes(), unload_boot.bytes()).map_err(|_| step(11, -22))?;
        super::validate_acr_dma(&recovery).map_err(|e| step(11, e))?;
        // The code window below the instance block is 64 KiB.
        if acr.image_size() > CODE_BYTES || recovery.image_size() > CODE_BYTES {
            return Err(step(12, -27));
        }
        Ok(PreparedFirmware {
            load_ucode,
            load_boot,
            shadow,
            load,
            unload,
            unload_boot,
        })
    }
}
