//! Compute instruction-level preemption (CILP) of a GP100 context: FECS saves a kernel in the
//! middle of its instructions, so a context switch or a kill does not wait for the kernel's end.
//!
//! Offsets and values are those of nvgpu for gp10b (<https://github.com/OE4T/linux-nvgpu>, branch
//! `patches-rel-36`):
//! - The mode is one word of the context's MAIN image (`hw_ctxsw_prog_gp10b.h`). It needs no
//!   buffer: those of `common/gr/ctx.c` belong to graphics preemption.
//! - A new context starts with its save counters at 0 (`gp10b_ctxsw_prog_init_ctxsw_hdr_data`).
//!   They show how FECS saved it.
//! - FECS reports a finished save only when a debugger asked for it. Nothing here does; an
//!   interrupt that comes anyway is cleared as in `gp10b_gr_intr_handle_fecs_error`.

use crate::gpu::bar0_poll::is_pri_fault_word;
use crate::gpu::cilp_preempt::ComputePreemptMode;
use crate::gpu::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// `compute_preemption_options` of a MAIN image; its values are those of [`ComputePreemptMode`].
pub const COMPUTE_MODE: u64 = 0x84;
/// `num_wfi_save_ops`, `num_cta_save_ops` and `num_cilp_save_ops` of a MAIN image.
pub const WFI_SAVES: u64 = 0xd0;
pub const CTA_SAVES: u64 = 0xd4;
pub const CILP_SAVES: u64 = 0xdc;

/// `gr_intr_fecs_error`: FECS has a host interrupt.
pub const PGRAPH_INTR_FECS_ERROR: u32 = 1 << 19;
/// `gr_fecs_host_int_status` and `gr_fecs_host_int_clear`.
pub const FECS_HOST_INT_STATUS: u32 = 0x40_9c18;
pub const FECS_HOST_INT_CLEAR: u32 = 0x40_9c20;
/// `ctxsw_intr1` in both: a CILP save has finished.
pub const FECS_HOST_INT_SAVE_DONE: u32 = 1 << 1;

pub mod note {
    /// How a context was saved, when its group goes: `cilp << 16 | cta`, then `mode << 16 | wfi`.
    pub const SAVES: u32 = 0x4349_0010;
    pub const MODE_WFI: u32 = 0x4349_0011;
    /// A context did not take CILP: 1 when it runs with CTA, 2 when that failed too.
    pub const FALLBACK: u32 = 0x4349_0012;
    /// How many finished saves FECS reported, at the first and every 1024th.
    pub const SAVE_DONE: u32 = 0x4349_0014;
    /// A preempt did not finish in time: `stage << 16 | group`. Stage 1: an earlier one was still
    /// pending and nothing was written; stage 2: the preempt of this group.
    pub const PREEMPT_TIMEOUT: u32 = 0x4349_0015;
    /// Contexts of one activation that get [`SAVES`] and [`MODE_WFI`].
    pub const CONTEXTS: u32 = 32;
}

/// The mode that `NV2080_CTRL_GR_SET_CTXSW_PREEMPTION_MODE` names in `cilpPreemptMode`.
pub const fn requested_mode(word: u32) -> Option<ComputePreemptMode> {
    match word {
        0 => Some(ComputePreemptMode::Wfi),
        1 => Some(ComputePreemptMode::Cta),
        2 => Some(ComputePreemptMode::Cilp),
        _ => None,
    }
}

/// The values of [`note::SAVES`] and [`note::MODE_WFI`]. Each half ends at 0xffff, which is also
/// what a word that did not read gives.
pub fn save_notes(
    mode: Option<u32>,
    wfi: Option<u32>,
    cta: Option<u32>,
    cilp: Option<u32>,
) -> (u32, u32) {
    let half = |word: Option<u32>| word.map_or(0xffff, |word| word.min(0xffff));
    (half(cilp) << 16 | half(cta), half(mode) << 16 | half(wfi))
}

/// Clears "save done" at FECS. `None` when `gr_intr`, the value of `PGRAPH_INTR`, does not come
/// from it; else the other host interrupts of FECS, which stay as they are.
pub fn acknowledge_save(io: &mut impl RegisterIo, gr_intr: u32) -> Result<Option<u32>, NvStatus> {
    if gr_intr & PGRAPH_INTR_FECS_ERROR == 0 {
        return Ok(None);
    }
    let host = io.read32(FECS_HOST_INT_STATUS)?;
    if is_pri_fault_word(host) || host & FECS_HOST_INT_SAVE_DONE == 0 {
        return Ok(None);
    }
    io.write32(FECS_HOST_INT_CLEAR, FECS_HOST_INT_SAVE_DONE)?;
    Ok(Some(host & !FECS_HOST_INT_SAVE_DONE))
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    struct Fecs {
        status: u32,
        writes: std::vec::Vec<(u32, u32)>,
    }

    impl RegisterIo for Fecs {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            assert_eq!(offset, FECS_HOST_INT_STATUS);
            Ok(self.status)
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.writes.push((offset, value));
            Ok(())
        }
    }

    #[test]
    fn only_a_finished_save_is_acknowledged() {
        for (gr_intr, status, rest) in [
            (0x8_0000, 0x2, Some(0)),
            (0x8_0010, 0x3, Some(1)),
            (0x8_0000, 0x1, None),
            (0x10, 0x2, None),
            (0x8_0000, u32::MAX, None),
            (0x8_0000, 0xbadf_1002, None),
        ] {
            let mut fecs = Fecs {
                status,
                writes: std::vec::Vec::new(),
            };
            assert_eq!(acknowledge_save(&mut fecs, gr_intr), Ok(rest));
            let cleared: &[_] = if rest.is_some() {
                &[(0x40_9c20, 2)]
            } else {
                &[]
            };
            assert_eq!(fecs.writes, cleared);
        }
    }

    #[test]
    fn the_requested_mode_is_the_word_of_the_image() {
        for word in 0..3 {
            assert_eq!(requested_mode(word).map(|mode| mode as u32), Some(word));
        }
        assert_eq!(requested_mode(3), None);
    }

    #[test]
    fn save_notes_pack_and_saturate() {
        assert_eq!(
            save_notes(Some(2), Some(1), Some(3), Some(40)),
            (40 << 16 | 3, 2 << 16 | 1)
        );
        assert_eq!(
            save_notes(None, Some(0x1_0000), Some(0), Some(u32::MAX)),
            (0xffff_0000, 0xffff_ffff)
        );
    }
}
