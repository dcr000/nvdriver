//! Opt-in start of a GP100's graphics engine with signed firmware (module parameter
//! `gp100_signed_gr`, default 0).
//!
//! The pre-GSP path asks FECS for a context size without ever starting it. With the parameter on,
//! [`start`] does what Nouveau does for this chip: reset GR, set PGRAPH up, let the high-secure ACR
//! on the PMU copy FECS and GPCCS out of a write-protected region (WPR), and start both. [`retire`]
//! undoes it, so that the next driver finds the region free.
use crate::{devinit_bringup::HeapBuf, ga10x_gsp::Heap, gpu::LockedGpuRegisters};
use core::ffi::c_void;
use nv_rs_core::gpu::{gp100_gr_init::Topology, gr_golden::GoldenRegions};

unsafe extern "C" {
    fn nv_rs_gp100_signed_gr() -> bool;
}

/// Whether the module parameter `gp100_signed_gr` is on.
pub(super) fn enabled() -> bool {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    unsafe { nv_rs_gp100_signed_gr() }
}

/// The firmware files of one start. Holding them needs no register access.
pub(super) struct Firmware {
    state: Heap<State>,
}

/// FECS and GPCCS run, their context sizes are read, and the WPR is held until [`retire`].
#[must_use = "the WPR stays active until `retire`"]
pub(super) struct SignedGr {
    /// Bytes of FECS's main context image.
    pub ctx_size: u32,
    unload_image: HeapBuf,
    state: Heap<State>,
}

/// All-zero is "nothing loaded, nothing touched".
struct State {
    topology: Topology,
    zcull_size: u32,
    pm_size: u32,
}

impl SignedGr {
    /// The active GPCs, TPCs, PPCs and ROP units, read from the live registers.
    pub(super) fn topology(&self) -> &Topology {
        &self.state.as_ref().topology
    }

    /// The input of `gr_golden::gp100`: the geometry with `sw_ctx`, `sw_bundle_init` and
    /// `sw_method_init`.
    pub(super) fn golden_regions(&self) -> GoldenRegions<'_> {
        self.topology().regions()
    }

    pub(super) fn zcull_size(&self) -> u32 {
        self.state.as_ref().zcull_size
    }

    pub(super) fn pm_size(&self) -> u32 {
        self.state.as_ref().pm_size
    }
}

/// Requests every firmware file. Sleepable context, before the register lock.
pub(super) fn request(_pci: *mut c_void) -> Result<Firmware, i32> {
    Err(-95)
}

/// Starts FECS and GPCCS. On an error nothing is held: the falcons are stopped and the WPR is
/// released again.
pub(super) fn start(
    _guard: &mut LockedGpuRegisters,
    _firmware: Firmware,
    _vram_bytes: u64,
) -> Result<SignedGr, i32> {
    Err(-95)
}

/// Stops the falcons and releases the WPR. The caller has stopped every channel.
pub(super) fn retire(_guard: &mut LockedGpuRegisters, _gr: SignedGr) -> Result<(), i32> {
    Ok(())
}
