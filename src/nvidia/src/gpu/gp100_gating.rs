//! Tesla P100 (GP100, `10de:15f8`): the clock-gating words NVIDIA's driver writes at every start
//! and our GP100 path never writes (report 40). Opt-in by the module parameter `gp100_gating` (a
//! bit mask, default 0), applied once per start right after the GP100 graphics init
//! (`gp100_gr::NonContextInit::initialize`), before the context-switch firmware and the golden
//! context: the point where NVIDIA's host writes its graphics gating words.
//!
//! **What the words are.** Second-level (SLCG) and block-level (BLCG) clock gating, unit by
//! unit, as NVIDIA's public nvgpu lists name them (`gp106_gating_reglist.c` /
//! `gp10b_gating_reglist.c`: `slcg_*` / `blcg_*`, each with a "prod" and a "disable" value).
//! A BLCG word of 0 means the block's clock never stops; an SLCG word with a bit set keeps one
//! sub-unit's clock running. NVIDIA writes 138 of the nvgpu entries plus 10 hub words in the same
//! blocks (`0x9a0000`/`0x9a0280`, `0x1facb0`/`0x1facb4`, `0x13c820..0x13c924`, `0x13dc04/08`);
//! values are NVIDIA's own (`data/stock-final-writes.txt`, card 0a; the same on card 09), seven
//! of them differ from nvgpu's prod (NVIDIA's dGPU values).
//!
//! **Groups** (bits of `gp100_gating`):
//! - [`GROUP_MEM`] (1): FB, HSHUB, L2 and crossbar (23 words).
//! - [`GROUP_FBPA`] (2): `0x9a0000 = 0x43`, `0x9a0280 = 0` (FBPA broadcast; write only, this code
//!   never reads the broadcast window).
//! - [`GROUP_HOST`] (4): bus, copy engines, FIFO, THERM, chiplet, PRI ring, perf (14 words).
//! - [`GROUP_GR`] (8): the graphics engine (105 words, broadcast addresses; read back at the
//!   GPC0 / TPC0 unicast copies).
//! - [`GROUP_PDISP`] (0x10): clear `NV_PMC_ENABLE_PDISP` (`0x200` bit 30; `pascal_gp100_dev_pmc.h`),
//!   as NVIDIA's host does at every start (it ends at `0x1fecf1f1`, ours at `0x5fecf1f1`).
//! - [`READ_ONLY`] (0x80): read and note, write nothing.
//!
//! The PMU's own four gating words (`0x10a134`, `0x10aa70/74`, `0x10ae74`) are not here: NVIDIA
//! rewrites them before every PMU start and our PMU resets would undo them.
//!
//! **Checks.** Each readable word must hold, before any write of its group: NVIDIA's value, the
//! value our driver was recorded with (card 09, 2026-12-04), 0 for a BLCG word, or for an SLCG
//! word a value whose set bits all lie in nvgpu's disable mask (for the four hub and crossbar SLCG
//! words nvgpu does not list: in the value they read after a cold start). A sentinel (`0xbad.....`) never
//! passes. One word that fails refuses its whole group (nothing of it written); other groups go on.
//! After the writes each readable word is read again and compared with what NVIDIA's driver
//! reads there (some written bits read back 0, e.g. bit 15 of every BLCG word).

/// `gp100_gating` bits.
pub const GROUP_MEM: u32 = 1;
pub const GROUP_FBPA: u32 = 2;
pub const GROUP_HOST: u32 = 4;
pub const GROUP_GR: u32 = 8;
pub const GROUP_PDISP: u32 = 0x10;
pub const READ_ONLY: u32 = 0x80;
/// The groups with table words.
pub const TABLE_GROUPS: u32 = GROUP_MEM | GROUP_FBPA | GROUP_HOST | GROUP_GR;
/// Every bit `gp100_gating` may carry.
pub const KNOWN_BITS: u32 = TABLE_GROUPS | GROUP_PDISP | READ_ONLY;

pub const BOOT0: u32 = 0x0000_0000;
pub const GP100_BOOT0: u32 = 0x1300_00a1;
pub const PCI_ID: u32 = 0x0008_8000;
pub const P100_PCI_ID: u32 = 0x15f8_10de;
pub const PMC_ENABLE: u32 = 0x0000_0200;
pub const PMC_ENABLE_PDISP: u32 = 1 << 30;

/// Bring-up notes `0x4c47_0470..0x4c47_047e` (`docs/GPU_BRINGUP_GUIDE.md`).
pub mod note {
    /// Result: groups written | refused groups << 8 | `0x80` read-only; `0x8000_0000 | code << 16`
    /// when nothing was even read (`super::refusal`).
    pub const RESULT: u32 = 0x4c47_0470;
    /// The first word that refused a group, and the value read there.
    pub const REFUSED_AT: u32 = 0x4c47_0471;
    pub const REFUSED_VALUE: u32 = 0x4c47_0472;
    /// `PMC_ENABLE` before and after.
    pub const PMC_BEFORE: u32 = 0x4c47_0473;
    pub const PMC_AFTER: u32 = 0x4c47_0474;
    /// Per group: words at NVIDIA's value before << 20 | after << 10 | words read (after = 0 when
    /// nothing was written).
    pub const MEM_COUNTS: u32 = 0x4c47_0475;
    pub const HOST_COUNTS: u32 = 0x4c47_0476;
    pub const GR_COUNTS: u32 = 0x4c47_0477;
    /// Samples, before and after: FE `0x4041f0`, FIFO `0x26ac`, FB `0x100d10`.
    pub const FE_BEFORE: u32 = 0x4c47_0478;
    pub const FE_AFTER: u32 = 0x4c47_0479;
    pub const FIFO_BEFORE: u32 = 0x4c47_047a;
    pub const FIFO_AFTER: u32 = 0x4c47_047b;
    pub const FB_BEFORE: u32 = 0x4c47_047c;
    pub const FB_AFTER: u32 = 0x4c47_047d;
    /// Readable words that did not read back NVIDIA's value after the writes (all groups).
    pub const MISMATCHES: u32 = 0x4c47_047e;
}

/// Codes of a refusal before any group was read (`note::RESULT` = `0x8000_0000 | code << 16`).
pub mod refusal {
    pub const UNKNOWN_BITS: u32 = 1;
    pub const BOARD: u32 = 2;
    pub const ACCESS: u32 = 3;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Block-level gating word (`blcg_*`, and the hub words written with BLCG-like values).
    Block,
    /// Second-level gating word (`slcg_*`, and the hub words written 0 next to them).
    Second,
}

/// One word NVIDIA's host writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    pub group: u32,
    /// Address NVIDIA writes (a broadcast address for graphics words).
    pub write: u32,
    /// Value NVIDIA writes (its last value of the start).
    pub value: u32,
    /// Where to read it back (unicast GPC0/TPC0 copy for broadcast words); 0 = never read.
    pub read_at: u32,
    /// Read there under NVIDIA's driver (card 09).
    pub stock_read: u32,
    /// Read there under our driver (card 09, after NVIDIA's driver had the card).
    pub ours_read: u32,
    /// nvgpu's disable value (`gp106_gating_reglist.c`), when nvgpu lists the word. For the four
    /// hub and crossbar SLCG words nvgpu does not list (`0x1facb4`, `0x13c824`, `0x13dc08`,
    /// `0x13c924`): the value both cards read after our own cold start (every sub-unit clock
    /// running, 2026-12-05), used the same way.
    pub disable: Option<u32>,
    pub kind: Kind,
}

const MEM: u32 = GROUP_MEM;
const FBPA: u32 = GROUP_FBPA;
const HOST: u32 = GROUP_HOST;
const GR: u32 = GROUP_GR;
const NO_READ: u32 = 0;
const NONE: u32 = u32::MAX;

#[allow(clippy::too_many_arguments)]
const fn e(
    group: u32,
    write: u32,
    value: u32,
    read_at: u32,
    stock_read: u32,
    ours_read: u32,
    disable: u32,
    kind: Kind,
) -> Entry {
    Entry {
        group,
        write,
        value,
        read_at,
        stock_read,
        ours_read,
        disable: if disable == NONE { None } else { Some(disable) },
        kind,
    }
}

/// NVIDIA's writes in its own order (card 0a, start 1 of `stock2-0a`, 35.24 s .. 36.41 s).
#[rustfmt::skip]
pub const TABLE: &[Entry] = &[
    e(HOST, 0x104204, 0x00000040, 0x104204, 0x00000040, 0x00000040, 0x000007fe, Kind::Second), // slcg_ce2
    e(HOST, 0x104200, 0x00008242, 0x104200, 0x00000042, 0x00000042, 0x00000000, Kind::Block), // blcg_ce
    e(HOST, 0x0206b8, 0x00000000, 0x0206b8, 0x00000000, 0x00000000, 0x0000000f, Kind::Second), // slcg_therm
    e(MEM, 0x100d10, 0x0000c242, 0x100d10, 0x00004042, 0x00004042, 0x00000000, Kind::Block), // blcg_fb
    e(MEM, 0x100d30, 0x0000c242, 0x100d30, 0x00004042, 0x00004042, 0x00000000, Kind::Block), // blcg_fb
    e(MEM, 0x100d3c, 0x00000242, 0x100d3c, 0x00000042, 0x00000042, 0x00000000, Kind::Block), // blcg_fb
    e(MEM, 0x100d48, 0x0000c242, 0x100d48, 0x00004042, 0x00004042, 0x00000000, Kind::Block), // blcg_fb
    e(MEM, 0x100c98, 0x00004242, 0x100c98, 0x00004042, 0x00004042, 0x00000000, Kind::Block), // blcg_fb
    e(MEM, 0x1facb0, 0x00004242, 0x1facb0, 0x00004042, 0x00004042, NONE, Kind::Block), // hshub
    e(FBPA, 0x9a0000, 0x00000043, NO_READ, 0, 0, NONE, Kind::Block), // fbpa_bcast
    e(MEM, 0x17e030, 0x00000044, 0x17e030, 0x00000044, 0x00000044, 0x00000000, Kind::Block), // blcg_ltc
    e(MEM, 0x17e040, 0x00000044, 0x17e040, 0x00000044, 0x00000044, 0x00000000, Kind::Block), // blcg_ltc
    e(MEM, 0x17e3e0, 0x00000044, 0x17e3e0, 0x00000044, 0x00000044, 0x00000000, Kind::Block), // blcg_ltc
    e(MEM, 0x17e3c8, 0x00000044, 0x17e3c8, 0x00000044, 0x00000044, 0x00000000, Kind::Block), // blcg_ltc
    e(MEM, 0x100d14, 0x00000000, 0x100d14, 0x00000000, 0x00000000, 0xfffffffe, Kind::Second), // slcg_fb
    e(MEM, 0x100c9c, 0x00000000, 0x100c9c, 0x00000000, 0x00000000, 0x000001fe, Kind::Second), // slcg_fb
    e(MEM, 0x1facb4, 0x00000000, 0x1facb4, 0x00000000, 0x00000000, 0x000001fe, Kind::Second), // hshub (cold read)
    e(MEM, 0x17e050, 0x00000000, 0x17e050, 0x00000000, 0x00000000, 0xfffffffe, Kind::Second), // slcg_ltc
    e(MEM, 0x17e35c, 0x00000000, 0x17e35c, 0x00000000, 0x00000000, 0xfffffffe, Kind::Second), // slcg_ltc
    e(FBPA, 0x9a0280, 0x00000000, NO_READ, 0, 0, NONE, Kind::Second), // fbpa_bcast
    e(MEM, 0x13c824, 0x00000000, 0x13c824, 0x00000000, 0x00000000, 0x7ffffffe, Kind::Second), // xbar (cold read)
    e(MEM, 0x13dc08, 0x00000000, 0x13dc08, 0x00000000, 0x00000000, 0xfffffffe, Kind::Second), // xbar (cold read)
    e(MEM, 0x13c924, 0x00000000, 0x13c924, 0x00000000, 0x00000000, 0x7ffffffe, Kind::Second), // xbar (cold read)
    e(MEM, 0x13cbe4, 0x00000000, 0x13cbe4, 0x00000000, 0x1ffffffe, 0x1ffffffe, Kind::Second), // slcg_xbar
    e(HOST, 0x001c00, 0x00000042, 0x001c00, 0x00000042, 0x00000042, 0x00000000, Kind::Block), // blcg_bus
    e(HOST, 0x001c04, 0x00000000, 0x001c04, 0x00000000, 0x00000000, 0x000003fe, Kind::Second), // slcg_bus
    e(GR, 0x418388, 0x00000000, 0x500388, 0x00000000, 0x00000000, 0x00000001, Kind::Second), // slcg_gr
    e(GR, 0x4041f0, 0x0000c646, 0x4041f0, 0x00004046, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x409890, 0x00000045, 0x409890, 0x00000045, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x4098b0, 0x0000007f, 0x4098b0, 0x0000007f, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x407000, 0x4000c242, 0x407000, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x405bf0, 0x0000c444, 0x405bf0, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x4078c0, 0x00004242, 0x4078c0, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x406000, 0x0000c444, 0x406000, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x405860, 0x0000c242, 0x405860, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x40590c, 0x0000c444, 0x40590c, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x408040, 0x00000404, 0x408040, 0x00000004, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x408810, 0x0000c242, 0x408810, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x408a80, 0x0000c242, 0x408a80, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x4089a8, 0x0000c242, 0x4089a8, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x41a890, 0x00004242, 0x41a890, 0x00004242, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x41a8b0, 0x0000007f, 0x41a8b0, 0x0000007f, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418c70, 0x0000c444, 0x500c70, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418cf0, 0x0000c444, 0x500cf0, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419020, 0x0000c242, 0x501020, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419038, 0x00000002, 0x501038, 0x00000002, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418898, 0x00004242, 0x500898, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a40, 0x0000c242, 0x504240, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a48, 0x0000c242, 0x504248, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a50, 0x0000c242, 0x504250, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a58, 0x0000c242, 0x504258, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a60, 0x0000c242, 0x504260, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a68, 0x0000c242, 0x504268, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a70, 0x0000c242, 0x504270, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a78, 0x0000c242, 0x504278, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419a80, 0x0000c242, 0x504280, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419cd4, 0x00000002, 0x5044d4, 0x00000002, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419cdc, 0x00000002, 0x5044dc, 0x00000002, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419c70, 0x0000c444, 0x504470, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419fd0, 0x0000c044, 0x5047d0, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419fd8, 0x0000c046, 0x5047d8, 0x00004046, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419fe0, 0x0000c044, 0x5047e0, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419fe8, 0x0000c042, 0x5047e8, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419ff0, 0x0000c045, 0x5047f0, 0x00004045, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419ff8, 0x00000002, 0x5047f8, 0x00000002, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419f90, 0x00000002, 0x504790, 0x00000002, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418500, 0x0000c244, 0x500500, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418608, 0x0000c242, 0x500608, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418688, 0x0000c242, 0x500688, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418718, 0x00000042, 0x500718, 0x00000042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418828, 0x00008444, 0x500828, 0x00000044, 0x00000044, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418bbc, 0x0000c242, 0x500bbc, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418970, 0x0000c242, 0x500970, 0x00004042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418d70, 0x0000c444, 0x500d70, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418f0c, 0x0000c444, 0x500f0c, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x418e0c, 0x0000c444, 0x500e0c, 0x00004044, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x419868, 0x00008242, 0x504068, 0x00000042, 0x00000000, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x41be28, 0x00008242, NO_READ, 0, 0, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x41bfe8, 0x0000c444, NO_READ, 0, 0, 0x00000000, Kind::Block), // blcg_gr
    e(GR, 0x41bed0, 0x0000c444, NO_READ, 0, 0, 0x00000000, Kind::Block), // blcg_gr
    e(MEM, 0x13c820, 0x0001004a, 0x13c820, 0x0001004a, 0x0001004a, NONE, Kind::Block), // xbar
    e(MEM, 0x13dc04, 0x0001004a, 0x13dc04, 0x0001004a, 0x0001004a, NONE, Kind::Block), // xbar
    e(MEM, 0x13c920, 0x0000004a, 0x13c920, 0x0000004a, 0x0000004a, NONE, Kind::Block), // xbar
    e(MEM, 0x13cbe0, 0x00000042, 0x13cbe0, 0x00000042, 0x00000000, 0x00000000, Kind::Block), // blcg_xbar
    e(GR, 0x4041f4, 0x00000002, 0x4041f4, 0x00000002, 0x07fffffe, 0x03fffffe, Kind::Second), // slcg_gr
    e(GR, 0x40917c, 0x00020008, 0x40917c, 0x00020008, 0x0003fffe, 0x0003fffe, Kind::Second), // slcg_gr
    e(GR, 0x409894, 0x00000040, 0x409894, 0x00000040, 0x03fffffe, 0x03fffffe, Kind::Second), // slcg_gr
    e(GR, 0x407004, 0x00000000, 0x407004, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x4078c4, 0x00000000, 0x4078c4, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x406004, 0x00000200, 0x406004, 0x00000200, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x405864, 0x00000000, 0x405864, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x405910, 0xfffffff0, 0x405910, 0xfffffff0, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x408044, 0x00000000, 0x408044, 0x00000000, 0x000007fe, 0x000007fe, Kind::Second), // slcg_gr
    e(GR, 0x408814, 0x00000000, 0x408814, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x408a84, 0x00000000, 0x408a84, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x4089ac, 0x00000000, 0x4089ac, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x408a24, 0x00000000, 0x408a24, 0x00000000, 0x0000ffff, 0x0000ffff, Kind::Second), // slcg_gr
    e(GR, 0x41a17c, 0x00020008, 0x41a17c, 0x00020008, 0x0003fffe, 0x0003fffe, Kind::Second), // slcg_gr
    e(GR, 0x41a894, 0x00000040, 0x41a894, 0x00000040, 0x03fffffe, 0x03fffffe, Kind::Second), // slcg_gr
    e(GR, 0x418c74, 0xffffffc0, 0x500c74, 0xffffffc0, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x418cf4, 0xfffffffc, 0x500cf4, 0xfffffffc, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x419024, 0x000001fe, 0x501024, 0x000001fe, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x41889c, 0x00000000, 0x50089c, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x419d24, 0x00000000, 0x504524, 0x00000000, 0x0000ffff, 0x0000ffff, Kind::Second), // slcg_gr
    e(GR, 0x419a44, 0x00000000, 0x504244, 0x00000000, 0x0000000e, 0x0000000e, Kind::Second), // slcg_gr
    e(GR, 0x419a4c, 0x00000000, 0x50424c, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x419a54, 0x00000000, 0x504254, 0x00000000, 0x0000003e, 0x0000003e, Kind::Second), // slcg_gr
    e(GR, 0x419a5c, 0x00000000, 0x50425c, 0x00000000, 0x0000000e, 0x0000000e, Kind::Second), // slcg_gr
    e(GR, 0x419a64, 0x00000000, 0x504264, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x419a6c, 0x00000000, 0x50426c, 0x00000000, 0x0000000e, 0x0000000e, Kind::Second), // slcg_gr
    e(GR, 0x419a74, 0x00000000, 0x504274, 0x00000000, 0x0000000e, 0x0000000e, Kind::Second), // slcg_gr
    e(GR, 0x419a7c, 0x00000000, 0x50427c, 0x00000000, 0x0000003e, 0x0000003e, Kind::Second), // slcg_gr
    e(GR, 0x419a84, 0x00000000, 0x504284, 0x00000000, 0x0000000e, 0x0000000e, Kind::Second), // slcg_gr
    e(GR, 0x419cd8, 0x00000000, 0x5044d8, 0x00000000, 0x001ffffe, 0x001ffffe, Kind::Second), // slcg_gr
    e(GR, 0x419ce0, 0x00000000, 0x5044e0, 0x00000000, 0x001ffffe, 0x001ffffe, Kind::Second), // slcg_gr
    e(GR, 0x419c74, 0x0000001e, 0x504474, 0x0000001e, 0x0000001e, 0x0000001e, Kind::Second), // slcg_gr
    e(GR, 0x419fd4, 0x00000000, 0x5047d4, 0x00000000, 0x0003fffe, 0x0003fffe, Kind::Second), // slcg_gr
    e(GR, 0x419fdc, 0xffedff00, 0x5047dc, 0xffedff00, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x419fe4, 0x00001b00, 0x5047e4, 0x00001b00, 0x00001ffe, 0x00001ffe, Kind::Second), // slcg_gr
    e(GR, 0x419ff4, 0x00000000, 0x5047f4, 0x00000000, 0x00003ffe, 0x00003ffe, Kind::Second), // slcg_gr
    e(GR, 0x419ffc, 0x00000000, 0x5047fc, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x418504, 0x00040000, 0x500504, 0x00040000, 0x0007fffe, 0x0007fffe, Kind::Second), // slcg_gr
    e(GR, 0x41860c, 0x00000000, 0x50060c, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x41868c, 0x00000000, 0x50068c, 0x00000000, 0x0000001e, 0x0000001e, Kind::Second), // slcg_gr
    e(GR, 0x41871c, 0x00000000, 0x50071c, 0x00000000, 0x0000003e, 0x0000003e, Kind::Second), // slcg_gr
    e(GR, 0x41882c, 0x00000000, 0x50082c, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x418bc0, 0x00000000, 0x500bc0, 0x00000000, 0x000001fe, 0x000001fe, Kind::Second), // slcg_gr
    e(GR, 0x418974, 0x00000000, 0x500974, 0x00000000, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_gr
    e(GR, 0x418d74, 0xffffffe0, 0x500d74, 0xffffffe0, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x418f10, 0xffffffe0, 0x500f10, 0xffffffe0, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x418e10, 0xfffffffe, 0x500e10, 0xfffffffe, 0xfffffffe, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x41986c, 0x00000104, 0x50406c, 0x00000104, 0x00fffffe, 0x00fffffe, Kind::Second), // slcg_gr
    e(GR, 0x41be2c, 0x04115fc0, NO_READ, 0, 0, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x41bfec, 0xfffffff0, NO_READ, 0, 0, 0xfffffffe, Kind::Second), // slcg_gr
    e(GR, 0x41bed4, 0xfffffff8, NO_READ, 0, 0, 0xfffffffe, Kind::Second), // slcg_gr
    e(HOST, 0x0026a4, 0x0000c242, 0x0026a4, 0x00004042, 0x00004042, 0x00000000, Kind::Block), // blcg_fifo
    e(HOST, 0x0026ac, 0x00000f40, 0x0026ac, 0x00000f40, 0x0001fffe, 0x0001fffe, Kind::Second), // slcg_fifo
    e(HOST, 0x1be018, 0x000001ff, 0x1be018, 0x000001ff, 0x00000000, 0x00000000, Kind::Second), // slcg_perf
    e(HOST, 0x1bc018, 0x000001ff, 0x1bc018, 0x000001ff, 0x00000000, 0x00000000, Kind::Second), // slcg_perf
    e(HOST, 0x1b8018, 0x000001ff, 0x1b8018, 0x000001ff, 0x00000000, 0x00000000, Kind::Second), // slcg_perf
    e(HOST, 0x1b4124, 0x00000001, 0x1b4124, 0x00000001, 0x00000000, 0x00000000, Kind::Second), // slcg_perf
    e(HOST, 0x10e07c, 0x00000000, 0x10e07c, 0x00000000, 0x00000000, 0x00000007, Kind::Second), // slcg_chiplet
    e(HOST, 0x10e17c, 0x00000000, 0x10e17c, 0x00000000, 0x00000000, 0x00000007, Kind::Second), // slcg_chiplet
    e(HOST, 0x1200a8, 0x00000000, 0x1200a8, 0x00000000, 0x00000000, 0x00000001, Kind::Second), // slcg_priring
];

/// Register access for [`apply`].
pub trait GateIo {
    fn read32(&mut self, register: u32) -> Result<u32, i32>;
    fn write32(&mut self, register: u32, value: u32) -> Result<(), i32>;
    fn note(&mut self, code: u32, value: u32);
}

/// A refusal before any group was read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub code: u32,
    pub register: u32,
    pub value: u32,
}

/// What [`apply`] did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Outcome {
    /// Groups written (bits as `gp100_gating`).
    pub written: u32,
    /// Groups refused by a word that failed its check.
    pub refused: u32,
    /// Readable words that did not read back NVIDIA's value after the writes.
    pub mismatches: u32,
}

const fn is_sentinel(value: u32) -> bool {
    value & 0xfff0_0000 == 0xbad0_0000
}

/// Whether `value`, read at `entry.read_at` before any write, lets its group go ahead.
pub fn accepted_before(entry: &Entry, value: u32) -> bool {
    if is_sentinel(value) {
        return false;
    }
    if value == entry.stock_read || value == entry.ours_read {
        return true;
    }
    match entry.kind {
        Kind::Block => value == 0,
        Kind::Second => entry.disable.is_some_and(|mask| value & !mask == 0),
    }
}

fn group_index(group: u32) -> Option<usize> {
    match group {
        GROUP_MEM => Some(0),
        GROUP_HOST => Some(1),
        GROUP_GR => Some(2),
        _ => None,
    }
}

fn read<I: GateIo>(io: &mut I, register: u32) -> Result<u32, Refusal> {
    io.read32(register).map_err(|errno| Refusal {
        code: refusal::ACCESS,
        register,
        value: errno as u32,
    })
}

fn sample<I: GateIo>(io: &mut I, register: u32, code: u32) -> Result<(), Refusal> {
    let value = read(io, register)?;
    io.note(code, value);
    Ok(())
}

fn run<I: GateIo>(io: &mut I, bits: u32) -> Result<Outcome, Refusal> {
    if bits & !KNOWN_BITS != 0 {
        return Err(Refusal {
            code: refusal::UNKNOWN_BITS,
            register: 0,
            value: bits,
        });
    }
    for (register, want) in [(BOOT0, GP100_BOOT0), (PCI_ID, P100_PCI_ID)] {
        let value = read(io, register)?;
        if value != want {
            return Err(Refusal {
                code: refusal::BOARD,
                register,
                value,
            });
        }
    }
    let read_only = bits & READ_ONLY != 0;
    // Read-only reads every group; otherwise the selected ones.
    let checked = if read_only {
        TABLE_GROUPS
    } else {
        bits & TABLE_GROUPS
    };
    let pmc = read(io, PMC_ENABLE)?;
    io.note(note::PMC_BEFORE, pmc);
    for (register, code) in [
        (0x4041f0, note::FE_BEFORE),
        (0x26ac, note::FIFO_BEFORE),
        (0x100d10, note::FB_BEFORE),
    ] {
        sample(io, register, code)?;
    }
    let mut out = Outcome::default();
    let mut counts = [(0u32, 0u32); 3];
    let mut first: Option<(u32, u32)> = None;
    for entry in TABLE
        .iter()
        .filter(|e| checked & e.group != 0 && e.read_at != NO_READ)
    {
        let value = read(io, entry.read_at)?;
        if let Some(i) = group_index(entry.group) {
            counts[i].1 += 1;
            if value == entry.stock_read {
                counts[i].0 += 1;
            }
        }
        if !accepted_before(entry, value) {
            out.refused |= entry.group;
            first.get_or_insert((entry.read_at, value));
        }
    }
    if let Some((register, value)) = first {
        io.note(note::REFUSED_AT, register);
        io.note(note::REFUSED_VALUE, value);
    }
    let notes = [note::MEM_COUNTS, note::HOST_COUNTS, note::GR_COUNTS];
    if read_only {
        for (i, code) in notes.iter().enumerate() {
            io.note(*code, (counts[i].0 << 20) | counts[i].1);
        }
        return Ok(out);
    }
    let go = bits & TABLE_GROUPS & !out.refused;
    for entry in TABLE.iter().filter(|e| go & e.group != 0) {
        io.write32(entry.write, entry.value)
            .map_err(|errno| Refusal {
                code: refusal::ACCESS,
                register: entry.write,
                value: errno as u32,
            })?;
    }
    out.written = go;
    if bits & GROUP_PDISP != 0 {
        let now = read(io, PMC_ENABLE)?;
        if now & PMC_ENABLE_PDISP != 0 {
            io.write32(PMC_ENABLE, now & !PMC_ENABLE_PDISP)
                .map_err(|errno| Refusal {
                    code: refusal::ACCESS,
                    register: PMC_ENABLE,
                    value: errno as u32,
                })?;
        }
        out.written |= GROUP_PDISP;
    }
    let pmc = read(io, PMC_ENABLE)?;
    io.note(note::PMC_AFTER, pmc);
    let mut after = [0u32; 3];
    for entry in TABLE
        .iter()
        .filter(|e| go & e.group != 0 && e.read_at != NO_READ)
    {
        let value = read(io, entry.read_at)?;
        if value == entry.stock_read {
            if let Some(i) = group_index(entry.group) {
                after[i] += 1;
            }
        } else {
            out.mismatches += 1;
        }
    }
    for (i, code) in notes.iter().enumerate() {
        io.note(*code, (counts[i].0 << 20) | (after[i] << 10) | counts[i].1);
    }
    for (register, code) in [
        (0x4041f0, note::FE_AFTER),
        (0x26ac, note::FIFO_AFTER),
        (0x100d10, note::FB_AFTER),
    ] {
        sample(io, register, code)?;
    }
    io.note(note::MISMATCHES, out.mismatches);
    Ok(out)
}

/// Applies `bits` (the `gp100_gating` value). `bits == 0` does nothing at all.
pub fn apply<I: GateIo>(io: &mut I, bits: u32) -> Result<Outcome, Refusal> {
    if bits == 0 {
        return Ok(Outcome::default());
    }
    let result = run(io, bits);
    match result {
        Ok(out) => {
            let ro = if bits & READ_ONLY != 0 { READ_ONLY } else { 0 };
            io.note(note::RESULT, out.written | (out.refused << 8) | ro);
        }
        Err(refusal) => {
            io.note(note::RESULT, 0x8000_0000 | (refusal.code << 16));
            io.note(note::REFUSED_AT, refusal.register);
            io.note(note::REFUSED_VALUE, refusal.value);
        }
    }
    result
}

#[cfg(test)]
#[path = "gp100_gating_tests.rs"]
mod tests;
