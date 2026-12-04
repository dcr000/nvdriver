// SPDX-License-Identifier: MIT
//! Per-chip Pascal graphics-context parameters used by the GP10x/GP100 CUDA runtime
//! (`kernel/gp107_gr.rs`). Values are Linux v6.8 Nouveau's gf100_grctx_func / gf100_gr_func:
//! GP107 = ctxgp107.c + gp107.c; GP104 and GP106 = ctxgp104.c + gp104.c; GP102 = ctxgp102.c +
//! gp102.c (adds the r408840 hook); GP100 = ctxgp100.c + gp100.c.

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
    /// grctx->gfxp_nr (GP10x); grctx->attrib_nr_max on GP100, which has no gfxp_nr.
    pub gfxp: u32,
    /// grctx->bundle_token_limit.
    pub token_limit: u32,
    /// grctx->r408840 present.
    pub r408840: bool,
    /// GP100: gp100_grctx_generate_attrib (no GPC 0xc44 write, PPC +0xc0 = attrib size,
    /// 0x418eec/0x41befc = 0), gp100_grctx_generate_attrib_cb_size rounding,
    /// gp100_gr_init_419c9c, no init_swdx_pes_mask (0x4181d0 is gp102+), PASCAL_A/PASCAL_COMPUTE_A.
    pub gp100: bool,
}

pub const GP107_GR: ChipGr = ChipGr {
    gpc_nr: 2,
    tpc_nr: 3,
    ppc_nr: 1,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x540,
    gfxp: 0xe94,
    token_limit: 0x300,
    r408840: false,
    gp100: false,
};
pub const GP104_GR: ChipGr = ChipGr {
    gpc_nr: 6,
    tpc_nr: 5,
    ppc_nr: 3,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x320,
    gfxp: 0xba8,
    token_limit: 0x900,
    r408840: false,
    gp100: false,
};
pub const GP102_GR: ChipGr = ChipGr {
    r408840: true,
    ..GP104_GR
};
/// gp100.c: gpc_nr 6, tpc_nr 5, ppc_nr 2. ctxgp100.c: bundle_token_limit 0x1080, attrib_nr_max 0x660,
/// attrib_nr 0x440, alpha_nr_max 0xc00, alpha_nr 0x800, no r408840.
pub const GP100_GR: ChipGr = ChipGr {
    gpc_nr: 6,
    tpc_nr: 5,
    ppc_nr: 2,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x440,
    gfxp: 0x660,
    token_limit: 0x1080,
    r408840: false,
    gp100: true,
};

/// Bytes of one attribute record.
pub const ATTR_RECORD_BYTES: u32 = 32;

impl ChipGr {
    /// Attribute circular buffer bytes: gp102_grctx_generate_attrib_cb_size
    /// (`(size * 0x20 + 127) & ~127`) or gp100_grctx_generate_attrib_cb_size
    /// (attrib_nr_max, `(size * 0x20 + 128) & ~127`).
    pub const fn attr_cb_bytes(&self, tpc_total: u32, gpcs: u32, ppc_tpc_max: u32) -> u32 {
        let size = self.alpha_max * tpc_total + gpcs * self.gfxp * self.ppc_nr as u32 * ppc_tpc_max;
        if self.gp100 {
            (size * ATTR_RECORD_BYTES + 128) & !127
        } else {
            (size * ATTR_RECORD_BYTES).next_multiple_of(128)
        }
    }

    /// Classes sw_method_init may address: FERMI_TWOD_A plus the chip's 3D and compute classes
    /// (GP100: PASCAL_A 0xc097 / PASCAL_COMPUTE_A 0xc0c0; GP10x: PASCAL_B 0xc197 / PASCAL_COMPUTE_B 0xc1c0).
    pub const fn method_class_allowed(&self, class: u16) -> bool {
        if self.gp100 {
            matches!(class, 0x902d | 0xc097 | 0xc0c0)
        } else {
            matches!(class, 0x902d | 0xc197 | 0xc1c0)
        }
    }

    /// The compute class of the chip (gp100.c / gp102.c sclass).
    pub const fn compute_class(&self) -> u32 {
        if self.gp100 {
            0xc0c0
        } else {
            0xc1c0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gp100_constants_follow_nouveau_gp100() {
        let c = GP100_GR;
        assert_eq!((c.gpc_nr, c.tpc_nr, c.ppc_nr), (6, 5, 2));
        assert_eq!(
            (c.alpha, c.alpha_max, c.beta, c.gfxp),
            (0x800, 0xc00, 0x440, 0x660)
        );
        assert_eq!(c.token_limit, 0x1080);
        assert_eq!((c.gp100, c.r408840), (true, false));
        assert_eq!(c.compute_class(), 0xc0c0);
        let allowed = [0xc097, 0xc0c0, 0xc1c0].map(|class| c.method_class_allowed(class));
        assert_eq!(allowed, [true, true, false]);
        assert_eq!([GP102_GR.gp100, GP104_GR.gp100, GP107_GR.gp100], [false; 3]);
        assert_eq!(GP104_GR.compute_class(), 0xc1c0);
    }

    #[test]
    fn gp100_attribute_buffer_rounding_and_fit() {
        // 28 TPCs (P100 PCIe, 56 SMs), 6 GPCs, up to 3 TPCs per PPC.
        let size = 0xc00 * 28 + 6 * 0x660 * 2 * 3;
        assert_eq!(GP100_GR.attr_cb_bytes(28, 6, 3), size * 0x20 + 128);
        // Bundle 0x3000 + pagepool 0x20000 + attributes within the runtime's 0x610000 golden buffer.
        let used = 0x3000 + 0x20000 + GP100_GR.attr_cb_bytes(30, 6, 3);
        assert_eq!(used.max(0x61_0000), 0x61_0000);
        // The GP10x rounding is unchanged.
        assert_eq!(
            GP104_GR.attr_cb_bytes(15, 3, 2),
            (0xc00 * 15 + 3 * 0xba8 * 3 * 2) * 0x20
        );
    }
}
