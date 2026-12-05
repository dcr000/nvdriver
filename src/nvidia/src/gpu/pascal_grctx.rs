// SPDX-License-Identifier: MIT
//! GP100 graphics-context parameters for the Pascal CUDA runtime (`kernel/gp100_gr.rs`).
//! Values are Linux v6.8 Nouveau's gf100_grctx_func / gf100_gr_func for GP100
//! (engine/gr/ctxgp100.c + gp100.c). The per-chip table form follows the GP104/GP106/GP102
//! generalisation of the runtime in PRs #358 and #411.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipGr {
    /// func->gpc_nr (max GPCs; layout stride of the 0x405ba0 table).
    pub gpc_nr: u32,
    /// func->tpc_nr (max TPCs per GPC; stride of the 0x4041c4 mask).
    pub tpc_nr: u32,
    /// func->ppc_nr (max PPCs per GPC).
    pub ppc_nr: usize,
    /// grctx->alpha_nr.
    pub alpha: u32,
    /// grctx->alpha_nr_max.
    pub alpha_max: u32,
    /// grctx->attrib_nr.
    pub beta: u32,
    /// grctx->attrib_nr_max.
    pub beta_max: u32,
    /// grctx->bundle_token_limit.
    pub token_limit: u32,
}

/// gp100.c: gpc_nr 6, tpc_nr 5, ppc_nr 2. ctxgp100.c: bundle_token_limit 0x1080, attrib_nr_max 0x660,
/// attrib_nr 0x440, alpha_nr_max 0xc00, alpha_nr 0x800.
pub const GP100_GR: ChipGr = ChipGr {
    gpc_nr: 6,
    tpc_nr: 5,
    ppc_nr: 2,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x440,
    beta_max: 0x660,
    token_limit: 0x1080,
};

/// Bytes of one attribute record.
pub const ATTR_RECORD_BYTES: u32 = 32;
/// PASCAL_COMPUTE_A (gp100.c sclass).
pub const GP100_COMPUTE_CLASS: u32 = 0xc0c0;

impl ChipGr {
    /// gp100_grctx_generate_attrib_cb_size: `(size * 0x20 + 128) & ~127` with attrib_nr_max.
    pub const fn attr_cb_bytes(&self, tpc_total: u32, gpcs: u32, ppc_tpc_max: u32) -> u32 {
        let size =
            self.alpha_max * tpc_total + gpcs * self.beta_max * self.ppc_nr as u32 * ppc_tpc_max;
        (size * ATTR_RECORD_BYTES + 128) & !127
    }
}

/// Classes GP100's sw_method_init may address: FERMI_TWOD_A, PASCAL_A 0xc097 and
/// PASCAL_COMPUTE_A 0xc0c0 (gp100.c sclass).
pub const fn gp100_method_class_allowed(class: u16) -> bool {
    matches!(class, 0x902d | 0xc097 | 0xc0c0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gp100_constants_follow_nouveau_gp100() {
        let c = GP100_GR;
        assert_eq!((c.gpc_nr, c.tpc_nr, c.ppc_nr), (6, 5, 2));
        assert_eq!(
            (c.alpha, c.alpha_max, c.beta, c.beta_max),
            (0x800, 0xc00, 0x440, 0x660)
        );
        assert_eq!(c.token_limit, 0x1080);
        let allowed = [0x902d, 0xc097, 0xc0c0, 0xc1c0, 0xc197].map(gp100_method_class_allowed);
        assert_eq!(allowed, [true, true, true, false, false]);
    }

    #[test]
    fn gp100_attribute_buffer_rounding_and_fit() {
        // 28 TPCs (P100 PCIe, 56 SMs), 6 GPCs, up to 3 TPCs per PPC.
        let size = 0xc00 * 28 + 6 * 0x660 * 2 * 3;
        assert_eq!(GP100_GR.attr_cb_bytes(28, 6, 3), size * 0x20 + 128);
        // Bundle 0x3000 + pagepool 0x20000 + attributes within the 0x610000 golden buffer.
        let used = 0x3000 + 0x20000 + GP100_GR.attr_cb_bytes(30, 6, 3);
        assert_eq!(used.max(0x61_0000), 0x61_0000);
    }
}
