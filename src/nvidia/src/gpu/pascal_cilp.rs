//! Compute instruction-level preemption (CILP) for the Tesla P100 (GP100) signed Pascal runtime,
//! behind the module parameter `gp100_cilp` (default 0 = off).
//!
//! What the public sources say a Pascal kernel driver does for CILP of a compute context (nvgpu
//! for gp10b, <https://github.com/OE4T/linux-nvgpu>, branch `patches-rel-36`):
//! - It writes `CILP` (2) to the compute preemption word of the context's MAIN image
//!   (`gp10b_ctxsw_prog_set_compute_preemption_mode_cilp`, `hal/gr/ctxsw_prog/ctxsw_prog_gp10b.c`;
//!   offset 0x84, CTA = 1, CILP = 2 in `include/nvgpu/hw/gp10b/hw_ctxsw_prog_gp10b.h`).
//! - It allocates no buffer for it: the preempt, spill, beta CB, page pool and RTV buffers are
//!   allocated and their pointers (MAIN 0x68 among them) written only for graphics preemption
//!   (GFXP): `nvgpu_gr_obj_ctx_set_graphics_preemption_mode` and
//!   `nvgpu_gr_obj_ctx_update_ctxsw_preemption_mode` (`common/gr/obj_ctx.c`),
//!   `nvgpu_gr_ctx_alloc_ctx_preemption_buffers` (`common/gr/ctx.c`, "Skip allocating the gfxp
//!   preemption buffers if GFXP mode is not set").
//! - It zeroes the MAIN save-operation counters of a new context (WFI 0xd0, CTA 0xd4, GFXP 0xd8,
//!   CILP 0xdc; `gp10b_ctxsw_prog_init_ctxsw_hdr_data`). Here they also serve as the proof that
//!   FECS really saved this context at instruction level.
//! - The FECS "CILP save done" host interrupt (`HOST_INT_STATUS` 0x409c18 bit 1, cleared by
//!   writing bit 1 of 0x409c20) is raised only after the driver asked FECS for it (debugger
//!   path, `gr_gp10b_set_cilp_preempt_pending`); `gp10b_gr_intr_handle_fecs_error`
//!   (`hal/gr/intr/gr_intr_gp10b_fusa.c`) clears it. This runtime never asks; if it fires anyway
//!   it is cleared the same way and counted.
//!
//! Everything here is pure; `kernel/rmapi_engine.rs` does the accesses.

use crate::gpu::cilp_preempt::ComputePreemptMode;

/// MAIN image `compute_preemption_options` (nvgpu `hw_ctxsw_prog_gp10b.h`).
pub const MAIN_COMPUTE_PREEMPTION_OPTIONS: u64 = 0x84;
/// MAIN image `num_wfi_save_ops`.
pub const MAIN_NUM_WFI_SAVE_OPS: u64 = 0xd0;
/// MAIN image `num_cta_save_ops`.
pub const MAIN_NUM_CTA_SAVE_OPS: u64 = 0xd4;
/// MAIN image `num_gfxp_save_ops`.
pub const MAIN_NUM_GFXP_SAVE_OPS: u64 = 0xd8;
/// MAIN image `num_cilp_save_ops`.
pub const MAIN_NUM_CILP_SAVE_OPS: u64 = 0xdc;
/// The counters `gp10b_ctxsw_prog_init_ctxsw_hdr_data` zeroes, in that order.
pub const MAIN_SAVE_OP_COUNTERS: [u64; 4] = [
    MAIN_NUM_WFI_SAVE_OPS,
    MAIN_NUM_CTA_SAVE_OPS,
    MAIN_NUM_GFXP_SAVE_OPS,
    MAIN_NUM_CILP_SAVE_OPS,
];

/// `NV_PGRAPH_PRI_FECS_HOST_INT_STATUS` (nvgpu `gr_fecs_host_int_status_r`).
pub const FECS_HOST_INT_STATUS: u32 = 0x40_9c18;
/// `NV_PGRAPH_PRI_FECS_HOST_INT_CLEAR` (nvgpu `gr_fecs_host_int_clear_r`).
pub const FECS_HOST_INT_CLEAR: u32 = 0x40_9c20;
/// `CTXSW_INTR1`, "a CILP ctxsw save has finished" (status bit and clear bit alike).
pub const FECS_HOST_INT_CTXSW_INTR1: u32 = 1 << 1;
/// `NV_PGRAPH_INTR_FECS_ERROR`, the PGRAPH summary bit of the FECS host interrupts.
pub const PGRAPH_INTR_FECS_ERROR: u32 = 1 << 19;

/// Bring-up note: a context's MAIN save counters at teardown, `cilp << 16 | cta` (each
/// saturated to 16 bits).
pub const NOTE_CILP_SAVES: u32 = 0x4349_0010;
/// Bring-up note: the same context's `mode << 16 | wfi` (mode = the 0x84 word read back).
pub const NOTE_CILP_MODE_WFI: u32 = 0x4349_0011;
/// Bring-up note: writing CILP to a MAIN failed; the context runs CTA (value: what failed,
/// 1 = the CILP word, 2 = the CTA word after it too).
pub const NOTE_CILP_FALLBACK: u32 = 0x4349_0012;
/// Bring-up note: the save counters of a new context could not be zeroed (value: offset).
pub const NOTE_CILP_COUNTERS: u32 = 0x4349_0013;
/// Bring-up note: FECS raised CTXSW_INTR1 (CILP save done) and it was cleared (value: count).
pub const NOTE_CILP_FECS_INTR1: u32 = 0x4349_0014;
/// Teardown counter notes per engine activation; later contexts are counted only.
pub const NOTE_CILP_TEARDOWN_LIMIT: u32 = 32;

/// The compute mode a Pascal `SET_CTXSW_PREEMPTION_MODE` word asks for (`cilpPreemptMode`:
/// WFI 0, CTA 1, CILP 2; `ctrl2080gr.h`). CILP becomes CTA unless `cilp_allowed`; this is the
/// CTA fallback of `RMFailOnNoCILP` = 0. `None`: not a compute mode.
pub const fn requested_compute_mode(word: u32, cilp_allowed: bool) -> Option<ComputePreemptMode> {
    match word {
        0 => Some(ComputePreemptMode::Wfi),
        1 => Some(ComputePreemptMode::Cta),
        2 if cilp_allowed => Some(ComputePreemptMode::Cilp),
        2 => Some(ComputePreemptMode::Cta),
        _ => None,
    }
}

/// The mode a MAIN image gets for `mode`: CILP only when `cilp_allowed`, else CTA.
pub const fn main_compute_mode(mode: ComputePreemptMode, cilp_allowed: bool) -> ComputePreemptMode {
    match mode {
        ComputePreemptMode::Cilp if !cilp_allowed => ComputePreemptMode::Cta,
        other => other,
    }
}

/// Whether `gp100_cilp` turns CILP on for this engine: the parameter is non-zero, the chip is a
/// GP100 and the signed Pascal graphics owner runs it.
pub const fn cilp_allowed(param: u32, is_gp100: bool, pascal_graphics: bool) -> bool {
    param != 0 && is_gp100 && pascal_graphics
}

/// The two teardown note values: `(cilp << 16 | cta, mode << 16 | wfi)`, each field saturated to
/// 16 bits. `None` for a counter that could not be read gives 0xffff.
pub fn teardown_note_values(
    mode: Option<u32>,
    wfi: Option<u32>,
    cta: Option<u32>,
    cilp: Option<u32>,
) -> (u32, u32) {
    let field = |v: Option<u32>| v.map_or(0xffff, |v| v.min(0xffff));
    (
        (field(cilp) << 16) | field(cta),
        (field(mode) << 16) | field(wfi),
    )
}

/// What the GR interrupt service does for a `PGRAPH_INTR` value with CILP on: `Some(bits)` when
/// FECS_ERROR is set and the FECS host status shows CTXSW_INTR1; `bits` is the value to write to
/// `FECS_HOST_INT_CLEAR`. Anything else in the host status is left to the existing path.
pub const fn fecs_intr1_clear(gr_intr: u32, host_status: u32) -> Option<u32> {
    if gr_intr & PGRAPH_INTR_FECS_ERROR != 0
        && host_status != u32::MAX
        && host_status & FECS_HOST_INT_CTXSW_INTR1 != 0
    {
        Some(FECS_HOST_INT_CTXSW_INTR1)
    } else {
        None
    }
}

/// The PGRAPH bits worth an error line once a CTXSW_INTR1 was cleared: FECS_ERROR is dropped when
/// INTR1 was the only FECS host bit (`host_status` read before the clear).
pub const fn gr_bits_after_intr1(gr_intr: u32, host_status: u32) -> u32 {
    if host_status & !FECS_HOST_INT_CTXSW_INTR1 == 0 {
        gr_intr & !PGRAPH_INTR_FECS_ERROR
    } else {
        gr_intr
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ComputePreemptMode::{Cilp, Cta, Wfi};

    /// The words `rmapi_engine` `CLONED_CONTEXT_HEADER` writes into a cloned MAIN.
    const CLONE_HEADER: [u64; 9] = [0x10, 0x14, 0x18, 0x1c, 0x20, 0x28, 0x2c, 0xf4, 0xf8];

    #[test]
    fn header_offsets_match_nvgpu_gp10b() {
        assert_eq!(MAIN_COMPUTE_PREEMPTION_OPTIONS, 0x84);
        assert_eq!(MAIN_SAVE_OP_COUNTERS, [0xd0, 0xd4, 0xd8, 0xdc]);
        for off in MAIN_SAVE_OP_COUNTERS {
            assert!(!CLONE_HEADER.contains(&off));
        }
        assert!(!CLONE_HEADER.contains(&MAIN_COMPUTE_PREEMPTION_OPTIONS));
        assert_eq!(Cta as u32, 1);
        assert_eq!(Cilp as u32, 2);
        assert_eq!(FECS_HOST_INT_STATUS, 0x409c18);
        assert_eq!(FECS_HOST_INT_CLEAR, 0x409c20);
    }

    #[test]
    fn parameter_off_keeps_the_cta_fallback() {
        assert_eq!(requested_compute_mode(0, false), Some(Wfi));
        assert_eq!(requested_compute_mode(1, false), Some(Cta));
        assert_eq!(requested_compute_mode(2, false), Some(Cta));
        assert_eq!(requested_compute_mode(3, false), None);
        assert_eq!(main_compute_mode(Cilp, false), Cta);
        assert_eq!(main_compute_mode(Cta, false), Cta);
        assert_eq!(main_compute_mode(Wfi, false), Wfi);
    }

    #[test]
    fn parameter_on_passes_cilp_through() {
        assert_eq!(requested_compute_mode(2, true), Some(Cilp));
        assert_eq!(requested_compute_mode(1, true), Some(Cta));
        assert_eq!(requested_compute_mode(0, true), Some(Wfi));
        assert_eq!(requested_compute_mode(7, true), None);
        assert_eq!(main_compute_mode(Cilp, true), Cilp);
        assert_eq!(main_compute_mode(Cta, true), Cta);
    }

    #[test]
    fn only_gp100_with_the_parameter_and_the_pascal_owner() {
        assert!(cilp_allowed(1, true, true));
        assert!(cilp_allowed(7, true, true));
        assert!(!cilp_allowed(0, true, true));
        assert!(!cilp_allowed(1, false, true));
        assert!(!cilp_allowed(1, true, false));
    }

    #[test]
    fn teardown_values_pack_and_saturate() {
        let (saves, mode_wfi) = teardown_note_values(Some(2), Some(1), Some(3), Some(40));
        assert_eq!(saves, 40 << 16 | 3);
        assert_eq!(mode_wfi, 2 << 16 | 1);
        let big = Some(0x1_0000);
        let (saves, mode_wfi) = teardown_note_values(Some(2), big, big, Some(5));
        assert_eq!(saves, 5 << 16 | 0xffff);
        assert_eq!(mode_wfi, 2 << 16 | 0xffff);
        let (saves, mode_wfi) = teardown_note_values(None, None, None, None);
        assert_eq!(saves, 0xffff_ffff);
        assert_eq!(mode_wfi, 0xffff_ffff);
    }

    #[test]
    fn fecs_intr1_is_cleared_only_when_it_is_there() {
        assert_eq!(fecs_intr1_clear(0x8_0000, 0x2), Some(0x2));
        assert_eq!(fecs_intr1_clear(0x8_0010, 0x3), Some(0x2));
        assert_eq!(fecs_intr1_clear(0x8_0000, 0x1), None);
        assert_eq!(fecs_intr1_clear(0x10, 0x2), None);
        assert_eq!(fecs_intr1_clear(0x8_0000, u32::MAX), None);
        assert_eq!(gr_bits_after_intr1(0x8_0010, 0x2), 0x10);
        assert_eq!(gr_bits_after_intr1(0x8_0010, 0x8_0002), 0x8_0010);
    }
}
