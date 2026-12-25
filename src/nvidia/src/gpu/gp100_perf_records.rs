//! GP100 (Tesla P100): the PMU board-object groups stock 580 RM writes into the PMU
//! super-surface, built from the card's VBIOS. Forked from `gv100_pmu_tables` (the four
//! PERF groups have the same layouts and surface offsets on GP100).
//!
//! Evidence: [O] — matched against the stock 580.196.07 super-surface of two Tesla
//! P100-PCIE-16GB (VBIOS 86.00.41.00.06), read back from VRAM after a stock init with the card
//! unbound (the surface holds its own VRAM address at +0x10600), and their VBIOS (PROM window).
//! [O] constants are marked. Every VBIOS read is bounds-checked: a table this code does not
//! understand yields `None`, never a panic.

/// One group as stock sends it: board-object class, super-surface offset of the group,
/// and the length of the region stock's command covers (zero-filled before writing).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    pub class: u8,
    pub surface: u32,
    pub region: u32,
}

/// In stock command order (#1..#4 of the captured stream).
pub const GROUPS: [Group; 4] = [
    Group {
        class: 0x1c,
        surface: 0x1d_1130,
        region: 0x8410,
    },
    Group {
        class: 0x1b,
        surface: 0x1c_0200,
        region: 0x1_0f30,
    },
    Group {
        class: 0x19,
        surface: 0x1a_23b0,
        region: 0x1_de50,
    },
    Group {
        class: 0x1a,
        surface: 0x15_a2a0,
        region: 0x4_8110,
    },
];

/// A VBIOS image with its BIT 'P' (v2) data located.
#[derive(Clone, Copy)]
pub struct Vbios<'a> {
    rom: &'a [u8],
    p: usize,
    /// The 'P' token's declared data size: slots at or past it are absent.
    p_len: usize,
    /// Pointers above `base` (the legacy image length) live in the extended image: add
    /// `expansion` (`gr_level::vbios_expansion`; strict `>` as in `gr_level::vbios_overrides`).
    base: u32,
    expansion: u32,
}

impl<'a> Vbios<'a> {
    /// `bit`: offset of the BIT header (`rom_bit::locate`).
    pub fn new(rom: &'a [u8], bit: u32, base: u32, expansion: u32) -> Option<Self> {
        let bit = bit as usize;
        let header_size = usize::from(*rom.get(bit + 8)?);
        let token_size = usize::from(*rom.get(bit + 9)?);
        let tokens = usize::from(*rom.get(bit + 10)?);
        if !(6..8).contains(&token_size) {
            return None;
        }
        let mut i = 0;
        while i < tokens {
            let t = bit + header_size + token_size * i;
            if *rom.get(t)? == 0x50 && *rom.get(t + 1)? == 2 {
                // BIT token: id, version, data size (u16), data pointer (u16).
                let size = usize::from(u16::from_le_bytes([*rom.get(t + 2)?, *rom.get(t + 3)?]));
                let data = usize::from(u16::from_le_bytes([*rom.get(t + 4)?, *rom.get(t + 5)?]));
                return Some(Self {
                    rom,
                    p: data,
                    p_len: size,
                    base,
                    expansion,
                });
            }
            i += 1;
        }
        None
    }

    fn b(&self, at: usize) -> Option<u8> {
        self.rom.get(at).copied()
    }
    fn u16(&self, at: usize) -> Option<u16> {
        Some(u16::from_le_bytes([self.b(at)?, self.b(at + 1)?]))
    }
    fn u32(&self, at: usize) -> Option<u32> {
        Some(u32::from_le_bytes([
            self.b(at)?,
            self.b(at + 1)?,
            self.b(at + 2)?,
            self.b(at + 3)?,
        ]))
    }
    fn remap(&self, pointer: u32) -> Option<usize> {
        let p = if pointer <= self.base {
            pointer
        } else {
            pointer.checked_add(self.expansion)?
        };
        let p = p as usize;
        (p < self.rom.len()).then_some(p)
    }
    /// BIT 'P' table pointer at `slot` (byte offset into the 'P' data). A slot outside
    /// the token's declared data size is absent, not read from whatever follows it.
    fn table(&self, slot: usize) -> Option<usize> {
        if slot.checked_add(4)? > self.p_len {
            return None;
        }
        self.remap(self.u32(self.p + slot)?)
    }
}

/// Bounds-checked byte writer over one group region.
struct Out<'s, S: FnMut(u32, u8)> {
    sink: &'s mut S,
    len: u32,
}
impl<S: FnMut(u32, u8)> Out<'_, S> {
    fn u8(&mut self, at: usize, v: u8) -> Option<()> {
        let at = u32::try_from(at).ok()?;
        if at >= self.len {
            return None;
        }
        (self.sink)(at, v);
        Some(())
    }
    fn u16(&mut self, at: usize, v: u16) -> Option<()> {
        let b = v.to_le_bytes();
        self.u8(at, b[0])?;
        self.u8(at + 1, b[1])
    }
    fn u32(&mut self, at: usize, v: u32) -> Option<()> {
        let b = v.to_le_bytes();
        let mut i = 0;
        while i < 4 {
            self.u8(at + i, b[i])?;
            i += 1;
        }
        Some(())
    }
    fn u64(&mut self, at: usize, v: u64) -> Option<()> {
        self.u32(at, v as u32)?;
        self.u32(at + 4, (v >> 32) as u32)
    }
    /// Copy `n` VBIOS bytes from `from` to `at`.
    fn copy(&mut self, at: usize, vb: &Vbios<'_>, from: usize, n: usize) -> Option<()> {
        let mut i = 0;
        while i < n {
            self.u8(at + i, vb.b(from + i)?)?;
            i += 1;
        }
        Some(())
    }
    fn mask_bits(&mut self, at: usize, n: usize) -> Option<()> {
        let mut i = 0;
        while i < n {
            let byte = at + i / 8;
            let mut v = 0u8;
            let mut j = i;
            while j < n && j / 8 == i / 8 {
                v |= 1 << (j % 8);
                j += 1;
            }
            self.u8(byte, v)?;
            i = j;
        }
        Some(())
    }
}

/// Writes group `index` (into `GROUPS`) as (offset within the group, byte) pairs. The
/// caller zero-fills `GROUPS[index].region` first; only fields are written. A byte may be
/// written more than once; the last write is the value. `None`: the VBIOS has a shape
/// this code does not handle (the region may then be partly written).
pub fn emit<S: FnMut(u32, u8)>(vb: &Vbios<'_>, index: usize, sink: &mut S) -> Option<()> {
    let g = GROUPS.get(index)?;
    let mut o = Out {
        sink,
        len: g.region,
    };
    match g.class {
        0x1c => pstate(vb, &mut o),
        0x1b => vpstate(vb, &mut o),
        0x19 => vfe_var(vb, &mut o),
        0x1a => vfe_equ(vb, &mut o),
        _ => None,
    }
}

// ------------------------------------------------------------------- VFE (P slot 0x20)

struct Vfe {
    at: usize,
    hdr: usize,
    var_sz: usize,
    var_n: usize,
    equ_sz: usize,
    equ_n: usize,
    /// Equations up to the first type-0 entry.
    ne: usize,
}

fn vfe(vb: &Vbios<'_>) -> Option<Vfe> {
    let at = vb.table(0x20)?;
    let mut v = Vfe {
        at,
        hdr: usize::from(vb.b(at + 1)?),
        var_sz: usize::from(vb.b(at + 2)?),
        var_n: usize::from(vb.b(at + 3)?),
        equ_sz: usize::from(vb.b(at + 4)?),
        equ_n: usize::from(vb.b(at + 5)?),
        ne: 0,
    };
    if v.var_sz < 22 || v.equ_sz < 24 || v.var_n > 16 {
        return None;
    }
    // [O] stock's count is every non-zero entry, and the serializers index entries
    // 0..count, which is only right for a table with no type-0 gaps (as on the reference
    // VBIOS). How stock lays out a sparse table is unknown, so refuse one. The dependency
    // masks are 64-bit.
    v.ne = contiguous_count(v.equ_n, |k| vb.b(v.equ(k)))?;
    if v.ne > 128 || contiguous_count(v.var_n, |k| vb.b(v.var(k))).is_none() {
        return None;
    }
    Some(v)
}
/// Number of leading non-zero type bytes among `n` entries; None if a non-zero entry
/// follows a zero one (a sparse table) or a read is out of bounds.
fn contiguous_count(n: usize, ty: impl Fn(usize) -> Option<u8>) -> Option<usize> {
    let mut count = 0;
    let mut gap = false;
    let mut k = 0;
    while k < n {
        if ty(k)? == 0 {
            gap = true;
        } else if gap {
            return None;
        } else {
            count += 1;
        }
        k += 1;
    }
    Some(count)
}

impl Vfe {
    fn var(&self, i: usize) -> usize {
        self.at + self.hdr + i * self.var_sz
    }
    fn equ(&self, i: usize) -> usize {
        self.at + self.hdr + self.var_n * self.var_sz + i * self.equ_sz
    }
}

/// Variables reading variable x (types 5/6 read bytes 9 and 10), transitively, incl. x.
fn var_dependents(vb: &Vbios<'_>, f: &Vfe, x: usize) -> Option<u32> {
    let mut s = 1u32 << x;
    let mut changed = true;
    while changed {
        changed = false;
        let mut i = 0;
        while i < f.var_n {
            let v = f.var(i);
            let t = vb.b(v)?;
            if s & (1 << i) == 0 && (t == 5 || t == 6) {
                let (a, b) = (u32::from(vb.b(v + 9)?), u32::from(vb.b(v + 10)?));
                if (a < 32 && s & (1 << a) != 0) || (b < 32 && s & (1 << b) != 0) {
                    s |= 1 << i;
                    changed = true;
                }
            }
            i += 1;
        }
    }
    Some(s)
}

/// A quadratic's `next` byte links a summed chain: the chain from i as a mask.
fn eq_chain(vb: &Vbios<'_>, f: &Vfe, mut i: usize) -> Option<u128> {
    let mut m = 0u128;
    while i < f.ne && m & (1u128 << i) == 0 {
        m |= 1u128 << i;
        let e = f.equ(i);
        let next = vb.b(e + 2)?;
        if vb.b(e)? == 1 && next != 0xff {
            i = usize::from(next);
        } else {
            break;
        }
    }
    Some(m)
}

/// Equations reading a variable of `vars` directly (types 1/3, byte 1), or a min/max/
/// compare whose referenced equation's chain contains one.
fn eq_dependents(vb: &Vbios<'_>, f: &Vfe, vars: u32) -> Option<u128> {
    let mut d = 0u128;
    let mut i = 0;
    while i < f.ne {
        let e = f.equ(i);
        let t = vb.b(e)?;
        let var = u32::from(vb.b(e + 1)?);
        if (t == 1 || t == 3) && var < 32 && vars & (1 << var) != 0 {
            d |= 1u128 << i;
        }
        i += 1;
    }
    let mut changed = true;
    while changed {
        changed = false;
        let mut i = 0;
        while i < f.ne {
            let e = f.equ(i);
            let refs = match vb.b(e)? {
                2 => Some((vb.b(e + 11)?, vb.b(e + 12)?)),
                3 => Some((vb.b(e + 15)?, vb.b(e + 16)?)),
                _ => None,
            };
            if d & (1u128 << i) == 0 {
                if let Some((a, b)) = refs {
                    let mut hit = false;
                    for r in [usize::from(a), usize::from(b)] {
                        if r < f.ne && eq_chain(vb, f, r)? & d != 0 {
                            hit = true;
                        }
                    }
                    if hit {
                        d |= 1u128 << i;
                        changed = true;
                    }
                }
            }
            i += 1;
        }
    }
    Some(d)
}

/// GV100 fuse id -> (bitfield word = width << 8 | shift, register). [O] only the ids this
/// VBIOS uses; an unknown id refuses the group.
const FUSE: [(u8, u32, u32); 7] = [
    (0x07, 0x0b00, 0x214a8),
    (0x08, 0x0200, 0x214a0),
    (0x09, 0x0b00, 0x212d4),
    (0x0a, 0x0200, 0x214a4),
    (0x0e, 0x0300, 0x216ec),
    (0x0f, 0x0504, 0x216ec),
    (0x0b, 0x1f00, 0x212ac), // [O] GP100 VFE variable 7
];

fn fuse(id: u8) -> Option<(u32, u32)> {
    let mut i = 0;
    while i < FUSE.len() {
        if FUSE[i].0 == id {
            return Some((FUSE[i].1, FUSE[i].2));
        }
        i += 1;
    }
    None
}

fn vfe_var<S: FnMut(u32, u8)>(vb: &Vbios<'_>, o: &mut Out<'_, S>) -> Option<()> {
    let f = vfe(vb)?;
    const HDR: usize = 0x30;
    const STRIDE: usize = 0x1e0;
    let mut n = 0usize;
    let mut i = 0;
    while i < f.var_n {
        if vb.b(f.var(i))? != 0 {
            n += 1;
        }
        i += 1;
    }
    o.u32(0, 0x02 | 0xff << 8 | 0x19 << 16)?;
    o.u32(4, n as u32)?;
    o.mask_bits(8, n)?;
    o.u8(0x28, vb.b(f.at + 6)?)?;
    let mut i = 0;
    while i < f.var_n {
        let v = f.var(i);
        let t = vb.b(v)?;
        if t == 0 {
            i += 1;
            continue;
        }
        let e = HDR + i * STRIDE;
        let pmu_type = match t {
            0x02 => 9,
            0x03 => 8,
            0x04 => 7,
            0x05 => 2,
            0x06 => 3,
            _ => 0,
        };
        o.u32(e, pmu_type)?;
        o.copy(e + 4, vb, v + 1, 8)?;
        if t != 5 && t != 6 {
            let deps = var_dependents(vb, &f, i)?;
            o.u16(e + 0x0c, deps as u16)?;
            let eqs = eq_dependents(vb, &f, deps)?; // [O] GP100: 78 equations, mask past 64 bits
            o.u64(e + 0x2c, eqs as u64)?;
            o.u64(e + 0x34, (eqs >> 64) as u64)?;
        }
        if t == 0x03 {
            o.u8(e + 0x13c, vb.b(v + 9)?)?;
            o.u32(e + 0x140, u32::from(vb.b(v + 10)?) << 5)?;
            o.u32(e + 0x144, u32::from(vb.b(v + 11)?) << 5)?;
            o.u32(e + 0x14c, 0x9600)?; // [O] constant, unexplained
        }
        if t == 0x05 || t == 0x06 {
            o.u8(e + 0x130, vb.b(v + 9)?)?;
            o.u8(e + 0x131, vb.b(v + 10)?)?;
        }
        if t == 0x04 {
            o.u16(e + 0x148, vb.u16(v + 13)?)?;
            o.u8(e + 0x14d, vb.b(v + 11)?)?;
            if vb.b(v + 12)? & 0x02 != 0 {
                o.u8(e + 0x144, 1)?;
                o.u8(e + 0x14c, 1)?;
            }
            o.u8(e + 0x14f, 1)?;
            o.u32(e + 0x154, vb.u32(v + 17)?)?;
            let (a, b) = (vb.b(v + 9)?, vb.b(v + 10)?);
            o.u8(e + 0x15c, a)?;
            o.u8(e + 0x15d, b)?;
            for (slot, id) in [(0x160usize, a), (0x1a0, b)] {
                let (word, reg) = fuse(id)?;
                o.u32(e + slot, 1)?;
                o.u32(e + slot + 4, 1)?;
                o.u32(e + slot + 8, word)?;
                o.u32(e + slot + 12, reg)?;
            }
        }
        i += 1;
    }
    Some(())
}

fn vfe_equ<S: FnMut(u32, u8)>(vb: &Vbios<'_>, o: &mut Out<'_, S>) -> Option<()> {
    let f = vfe(vb)?;
    const HDR: usize = 0x110;
    const STRIDE: usize = 0x90;
    o.u32(0, 0x05 | 0xff << 8 | 0x1a << 16)?;
    o.u32(4, f.ne as u32)?; // count includes the unsent type-4 entries [O]
    let mut mask = [0u8; 16];
    let mut i = 0;
    while i < f.ne {
        let v = f.equ(i);
        let t = vb.b(v)?;
        let pmu_type = match t {
            0x01 => 3,
            0x02 => 2,
            0x03 => 1,
            _ => {
                i += 1;
                continue;
            }
        };
        mask[i / 8] |= 1 << (i % 8);
        let e = HDR + i * STRIDE;
        o.u32(e, pmu_type)?;
        o.u16(e + 4, u16::from(vb.b(v + 1)?))?;
        let next = vb.b(v + 2)?;
        o.u16(
            e + 6,
            if next == 0xff {
                0xffff
            } else {
                u16::from(next)
            },
        )?;
        o.u8(e + 8, vb.b(v + 23)?)?;
        o.copy(e + 0x0c, vb, v + 3, 8)?;
        match t {
            0x01 => o.copy(e + 0x18, vb, v + 11, 12)?,
            0x02 => {
                o.u8(e + 0x18, vb.b(v + 13)? & 1)?;
                o.u16(e + 0x1a, u16::from(vb.b(v + 11)?))?;
                o.u16(e + 0x1c, u16::from(vb.b(v + 12)?))?;
            }
            _ => {
                o.u8(e + 0x18, vb.b(v + 17)?)?;
                o.u16(e + 0x1a, u16::from(vb.b(v + 15)?))?;
                o.u16(e + 0x1c, u16::from(vb.b(v + 16)?))?;
                o.copy(e + 0x20, vb, v + 11, 4)?;
            }
        }
        i += 1;
    }
    let mut k = 0;
    while k < 16 {
        o.u8(8 + k, mask[k])?;
        k += 1;
    }
    Some(())
}

// ------------------------------------------------------------------- PERF

fn vpstate<S: FnMut(u32, u8)>(vb: &Vbios<'_>, o: &mut Out<'_, S>) -> Option<()> {
    let t = vb.table(0x38)?;
    const HDR: usize = 0x40;
    const STRIDE: usize = 0x110;
    let (hs, es, n, ss, sn) = (
        usize::from(vb.b(t + 1)?),
        usize::from(vb.b(t + 2)?),
        usize::from(vb.b(t + 3)?),
        usize::from(vb.b(t + 4)?),
        usize::from(vb.b(t + 5)?),
    );
    if ss < 4 || sn > 32 {
        return None;
    }
    o.u32(0, 0x02 | 0x03 << 8 | 0x1b << 16)?; // E255; byte 1 = 3 here [O]
                                              // [O] entries whose type byte is 0xff are absent (GP100: 7 of 10 present, all first)
    let mut valid = 0usize;
    let mut mask = [0u8; 32];
    {
        let mut r = t + hs;
        let mut i = 0;
        while i < n {
            if vb.b(r)? != 0xff {
                valid += 1;
                mask[i / 8] |= 1 << (i % 8);
            }
            r += es + ss * sn;
            i += 1;
        }
    }
    o.u32(4, valid as u32)?;
    // The presence mask follows the source entry indices, not the count of valid entries
    // (a sparse table with absent slots in the middle keeps its bits at those slots).
    let mut k = 0;
    while k < n.div_ceil(8) {
        o.u8(8 + k, mask[k])?;
        k += 1;
    }
    // [O] AMBIGUOUS named-vpstate array (16 x u8 at +0x28, 0xff = unset), see the tool.
    let mut k = 0;
    while k < 16 {
        let v = match k {
            0 => vb.b(t + 8)?,
            2 => vb.b(t + 7)?,
            15 => vb.b(t + 11)?, // [O] GP100 header byte 11
            1 | 3 | 9 => vb.b(t + 6)?,
            // [O] GP100: unset slots are 0x28 in the bytes NVIDIA's first SET sends (the
            // super-surface holds 0xff there later, after the SET).
            _ => 0x28,
        };
        o.u8(0x28 + k, v)?;
        k += 1;
    }
    o.u8(0x38, n as u8)?;
    let mut rec = t + hs;
    let mut i = 0;
    while i < n {
        if vb.b(rec)? == 0xff {
            rec += es + ss * sn;
            i += 1;
            continue;
        }
        let e = HDR + i * STRIDE;
        o.u32(e, 3)?;
        let mut mask = 0u32;
        let mut d = 0;
        while d < sn {
            let sub = vb.u32(rec + es + d * ss)?;
            if sub != 0 {
                mask |= 1 << d;
                let (f, lo) = (sub & 0xfff, (sub >> 14) & 0xfff); // [O] 12-bit on GP100
                o.u32(e + 0x0c + d * 8, lo << 16 | f)?;
                o.u32(e + 0x10 + d * 8, f << 16 | f)?;
            }
            d += 1;
        }
        o.u32(e + 8, mask)?;
        rec += es + ss * sn;
        i += 1;
    }
    Some(())
}

fn pstate<S: FnMut(u32, u8)>(vb: &Vbios<'_>, o: &mut Out<'_, S>) -> Option<()> {
    let t = vb.table(0x00)?;
    const HDR: usize = 0x10;
    const STRIDE: usize = 0x420;
    let (hs, bs, n, ss, sn) = (
        usize::from(vb.b(t + 1)?),
        usize::from(vb.b(t + 2)?),
        usize::from(vb.b(t + 3)?),
        usize::from(vb.b(t + 4)?),
        usize::from(vb.b(t + 5)?),
    );
    // Each sub-entry takes 12 bytes from +0x14 of its record: refuse a count that would
    // spill into the next record (the group-wide bounds check would not catch it).
    if bs < 3 || ss < 6 || n > 32 || 0x14 + sn * 12 > STRIDE {
        return None;
    }
    o.u32(0, 0x01 | 0x04 << 8 | 0x1c << 16)?; // E32; byte 1 = 4 here [O]
    o.u32(4, n as u32)?;
    let (mut mask, mut count, mut last) = (0u32, 0u8, 0xffu8);
    let mut rec = t + hs;
    let mut i = 0;
    while i < n {
        if vb.b(rec)? != 0xff {
            mask |= 1 << i;
            count += 1;
            last = i as u8;
            let e = HDR + i * STRIDE;
            o.u32(e, 3)?; // [O] type
            o.u32(e + 4, u32::from(vb.b(rec + 2)?))?;
            o.u32(e + 8, 0x480)?; // [O] constant, unexplained
            o.u32(e + 0x0c, 1)?; // [O] constant
            let mut d = 0;
            while d < sn {
                let sb = rec + bs + d * ss;
                let nom = u32::from(vb.u16(sb)?);
                let mm = vb.u32(sb + 2)?;
                if nom != 0 || mm != 0 {
                    let (lo, hi) = (mm & 0x3fff, (mm >> 14) & 0x3fff);
                    let k = if d + 1 < sn { 1000 } else { 1 }; // [O] the last domain is not a clock
                    o.u32(e + 0x14 + d * 12, nom * k)?;
                    o.u32(e + 0x18 + d * 12, lo * k)?;
                    o.u32(e + 0x1c + d * 12, hi * k)?;
                }
                d += 1;
            }
        }
        rec += bs + ss * sn;
        i += 1;
    }
    o.u32(8, mask)?;
    o.u8(0x0c, sn as u8)?;
    o.u8(0x0d, last)?; // [O] index of the (last) valid pstate
    let _ = count;
    o.u8(0x0e, 2) // [O] 2 with one valid P-state on GP100; meaning unknown
}

#[cfg(test)]
#[path = "gp100_perf_records_tests.rs"]
mod tests;
