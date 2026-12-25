//! Compute instruction-level preemption (CILP) of a GP100 context: FECS saves a kernel in the
//! middle of its instructions, so a context switch or a kill does not wait for the kernel's end.
//!
//! Offsets and values are those of nvgpu for gp10b (<https://github.com/OE4T/linux-nvgpu>, branch
//! `patches-rel-36`, MIT):
//! - The mode is one word of the context's MAIN image (`hw_ctxsw_prog_gp10b.h`). It needs no
//!   buffer: those of `common/gr/ctx.c` belong to graphics preemption.
//! - A new context starts with its save counters at 0 (`gp10b_ctxsw_prog_init_ctxsw_hdr_data`).
//!   They show how FECS saved it.

/// `compute_preemption_options` of a MAIN image; its values are those of
/// [`ComputePreemptMode`](crate::gpu::cilp_preempt::ComputePreemptMode).
pub const COMPUTE_MODE: u64 = 0x84;
/// `num_wfi_save_ops`, `num_cta_save_ops` and `num_cilp_save_ops` of a MAIN image.
pub const WFI_SAVES: u64 = 0xd0;
pub const CTA_SAVES: u64 = 0xd4;
pub const CILP_SAVES: u64 = 0xdc;

pub mod note {
    /// How a context was saved, when its group goes: `cilp << 16 | cta`, then `mode << 16 | wfi`.
    pub const SAVES: u32 = 0x4349_0010;
    pub const MODE_WFI: u32 = 0x4349_0011;
    /// A context did not take CILP: 1 when it runs with CTA, 2 when that failed too.
    pub const FALLBACK: u32 = 0x4349_0012;
    /// The preempt of `group` did not finish in time: `stage << 16 | group`. Stage 1: the preempt of
    /// another group waited for it and was not written; stage 2: its own wait.
    pub const PREEMPT_TIMEOUT: u32 = 0x4349_0015;
    /// Contexts of one activation that get [`SAVES`] and [`MODE_WFI`].
    pub const CONTEXTS: u32 = 32;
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

#[cfg(test)]
mod tests {
    use super::*;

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
