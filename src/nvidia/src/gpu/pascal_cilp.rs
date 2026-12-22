//! Compute instruction-level preemption (CILP) of a GP100 context: FECS saves a kernel in the
//! middle of its instructions, so a context switch or a kill does not wait for the kernel's end.
//!
//! Offsets and values are those of nvgpu for gp10b (<https://github.com/OE4T/linux-nvgpu>, branch
//! `patches-rel-36`).
//!
//! FECS reports a finished save only when a debugger asked for it. Nothing here does; an interrupt
//! that comes anyway is cleared as in `gp10b_gr_intr_handle_fecs_error`.

use crate::gpu::bar0_poll::is_pri_fault_word;
use crate::gpu::cilp_preempt::ComputePreemptMode;
use crate::gpu::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// `gr_intr_fecs_error`: FECS has a host interrupt.
pub const PGRAPH_INTR_FECS_ERROR: u32 = 1 << 19;
/// `gr_fecs_host_int_status` and `gr_fecs_host_int_clear`.
pub const FECS_HOST_INT_STATUS: u32 = 0x40_9c18;
pub const FECS_HOST_INT_CLEAR: u32 = 0x40_9c20;
/// `ctxsw_intr1` in both: a CILP save has finished.
pub const FECS_HOST_INT_SAVE_DONE: u32 = 1 << 1;

pub mod note {
    /// How many finished saves FECS reported, at the first and every 1024th.
    pub const SAVE_DONE: u32 = 0x4349_0014;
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
}
