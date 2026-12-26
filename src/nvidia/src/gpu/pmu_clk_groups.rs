//! GV100 UNIT_CLK wire formats from the 580.178.04 RM and Falcon, verified
//! against the NVD-450 reference encoder and NVD-445 super-surface captures.
//!
//! The functions at the end write the rows of the VBIOS tables into the records. GP100 uses them
//! too (`gp100_clk_records`): what differs between the chips is an argument. Names from nvgpu in
//! this file are those of OE4T/linux-nvgpu, branch `l4t/l4t-r32.7.4` (MIT).

use crate::le::{get, idx, set};

use super::gv100_pmu_tables::{contiguous_count, pmu_rom_offset};
use super::pmu_pmgr::write_boardobjgrp_e32_header;
use super::pmu_surface_size::GV100_SUPER_SURFACE_BYTES;
use super::rom_bit::{self, BitClockPtrs};

pub const UNIT_CLK: u8 = 0x0d;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ClkGroup {
    Domain = 0x01,
    Prog = 0x02,
    Adc = 0x03,
    Nafll = 0x04,
    VfPoint = 0x05,
    FreqController = 0x06,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClkWindow {
    pub offset: usize,
    pub header: usize,
    pub entry: usize,
    pub len: usize,
}

impl ClkWindow {
    const fn new(offset: usize, header: usize, entry: usize, len: usize) -> Self {
        assert!(len >= header && (len - header).is_multiple_of(entry));
        assert!((offset + len) as u64 <= GV100_SUPER_SURFACE_BYTES);
        Self {
            offset,
            header,
            entry,
            len,
        }
    }
}

const DOMAIN_SET: ClkWindow = ClkWindow::new(0x079d30, 0x70, 0x190, 0x3270);
const PROG_SET: ClkWindow = ClkWindow::new(0x07f3f0, 0x30, 0xb0, 0xaf80);
const ADC_SET: ClkWindow = ClkWindow::new(0x079500, 0x30, 0x40, 0x0830);
const NAFLL_SET: ClkWindow = ClkWindow::new(0x07ebc0, 0x30, 0x40, 0x0830);
const VF_SET: ClkWindow = ClkWindow::new(0x08a370, 0x110, 0x20, 0x10110);
const FC_SET: ClkWindow = ClkWindow::new(0x07cfa0, 0x20, 0xe0, 0x1c20);

impl ClkGroup {
    pub const fn set_window(self) -> ClkWindow {
        match self {
            Self::Domain => DOMAIN_SET,
            Self::Prog => PROG_SET,
            Self::Adc => ADC_SET,
            Self::Nafll => NAFLL_SET,
            Self::VfPoint => VF_SET,
            Self::FreqController => FC_SET,
        }
    }
}

/// What a clocks table does not say about the ten domains of its chip.
pub(super) struct DomainChip {
    /// RM's internal clock ID, `NV2080_CTRL_CLK_DOMAIN_*` bit, noise aware.
    pub meta: [(u8, u32, bool); 10],
    /// The domains with an auxiliary position: GPC and memory, then 0xff.
    pub aux: [u8; 16],
    /// The domain that is noise aware when it is a fixed clock.
    pub fixed_aware: Option<usize>,
    /// Mask of the voltage rails. The header has their number (nvgpu `volt_rails_max`).
    pub rails: u8,
}

pub(super) const fn aux_domains(gpc: u8, mclk: u8) -> [u8; 16] {
    let mut aux = [0xff; 16];
    aux[0] = gpc;
    aux[1] = mclk;
    aux
}

const GV100_DOMAINS: DomainChip = DomainChip {
    meta: DOMAIN_META,
    aux: aux_domains(0, 2),
    fixed_aware: Some(9),
    rails: 1,
};

/// The voltages of a NAFLL's lookup table.
pub(super) struct Lut {
    pub min_uv: u32,
    pub step_uv: u32,
    pub points: u8,
    /// Whether the first FLL of a domain sets the table for all of them, or each FLL its own.
    pub shared: bool,
    /// nvgpu's `rail_idx_for_lut` of the GPC FLLs. It is 0 for the others.
    pub gpc_rail: u8,
}

const GV100_LUT: Lut = Lut {
    min_uv: LUT_MIN_UV,
    step_uv: LUT_STEP_UV,
    points: GPC_VF_POINTS as u8,
    shared: true,
    gpc_rail: 0,
};

const DOMAIN_META: [(u8, u32, bool); 10] = [
    (0x01, 0x000001, true),  // GPC
    (0x02, 0x000002, true),  // XBAR
    (0x05, 0x000010, false), // MCLK
    (0x03, 0x000004, true),  // SYS
    (0x04, 0x000008, false), // HUB
    (0x14, 0x100000, true),  // NVD
    (0x13, 0x080000, false), // PWR
    (0x07, 0x000040, false), // DISP
    (0x1a, 0x200000, false), // HOST
    (0x06, 0x000020, false), // PCIEGEN
];

pub const ADC_COUNT: usize = 7;
const NAFLL_COUNT: usize = 9;
const GPC_VF_POINTS: usize = 128;
const VF_PROGRAM_COUNT: usize = 5;
const VF_PROGRAM_DOMAINS: [usize; VF_PROGRAM_COUNT] = [0, 2, 7, 7, 7]; // GPC, MCLK, DISP
const VF_COUNT: usize = GPC_VF_POINTS + VF_PROGRAM_COUNT - 1;
const LUT_MIN_UV: u32 = 450_000;
const LUT_STEP_UV: u32 = 6_250;

const DOMAIN_COUNT: u8 = DOMAIN_META.len() as u8;
const PROG_COUNT: u8 = 23;
const PROG_SLAVE_COUNT: usize = 4;
const PROG_SLAVE_BYTES: usize = 3;
const PROG_BASE_BYTES: usize = 13;
const PROG_VF_OFFSET: usize = PROG_BASE_BYTES + PROG_SLAVE_COUNT * PROG_SLAVE_BYTES;
/// The VF entries of a CLK_PROG row, one per voltage rail: equation, first and last point.
const PROG_VF_ENTRY: usize = 0x0e;
const PROG_VF_ENTRY_BYTES: usize = 6;

// CLK_DOMAIN and CLK_PROG encode valid kinds with a zero type byte.
// ADC, NAFLL and FC use zero-type rows only as trailing padding.
pub(super) struct Table<'a> {
    bytes: &'a [u8],
    stride: usize,
}

impl<'a> Table<'a> {
    /// The first `count` rows of a table whose shape the caller has checked.
    pub(super) fn checked(bytes: &'a [u8], stride: usize, count: usize) -> Option<Self> {
        let header = usize::from(*bytes.get(1)?);
        let bytes = bytes.get(..header + stride * count)?;
        Some(Self { bytes, stride })
    }

    fn parse(bytes: &'a [u8], shape: [u8; 2], count: usize, padded: bool) -> Option<Self> {
        let [header, base_entry] = shape.map(usize::from);
        // Only CLK_PROG has the 13-byte base entry and appended slave/VF records.
        let stride = if base_entry == PROG_BASE_BYTES {
            PROG_VF_OFFSET + 2
        } else {
            base_entry
        };
        if !idx::eq(bytes.get(..3)?, &[0x10, shape[0], shape[1]]) {
            return None;
        }
        let raw_count = usize::from(*bytes.get(3)?);
        let rows = bytes.get(header..header + stride * raw_count)?;
        let active = if padded {
            contiguous_count(raw_count, |i| Some(rows[i * stride]))?
        } else {
            raw_count
        };
        if active != count {
            return None;
        }
        // CLK_PROG appends four slave records and one VF record to each base entry.
        if base_entry != stride && !idx::eq(&bytes[4..header], &[3, 4, 2, 1]) {
            return None;
        }
        Self::checked(bytes, stride, count)
    }

    fn header(&self) -> &'a [u8] {
        &self.bytes[..usize::from(self.bytes[1])]
    }

    pub(super) fn rows(&self) -> core::slice::ChunksExact<'a, u8> {
        self.bytes[self.header().len()..].chunks_exact(self.stride)
    }

    fn row(&self, index: usize) -> &'a [u8] {
        self.rows().nth(index).unwrap()
    }
}

/// Validated, borrowed GV100 v0x10 clock tables referenced by BIT 'C' v2.
pub struct ClkTables<'a> {
    domains: Table<'a>,
    progs: Table<'a>,
    naflls: Table<'a>,
    adcs: Table<'a>,
    controllers: Table<'a>,
    vf_programs: [u8; VF_PROGRAM_COUNT],
}

impl<'a> ClkTables<'a> {
    /// Table pointers above the legacy image length (`base`) are adjusted by `expansion`.
    pub fn parse(rom: &'a [u8], bit: u32, base: u32, expansion: u32) -> Option<Self> {
        let BitClockPtrs::V2 {
            clocks_table_ptr,
            clock_programming_ptr,
            nafll_table_ptr,
            adc_table_ptr,
            freq_controller_table_ptr,
            ..
        } = rom_bit::parse_last_bit_clock_v2_ptrs(rom, bit)?
        else {
            return None;
        };
        let table = |ptr, shape, count, padded| {
            if ptr == 0 {
                return None;
            }
            let start = pmu_rom_offset(rom.len(), ptr, base, expansion)?;
            Table::parse(&rom[start..], shape, count, padded)
        };
        let mut tables = Self {
            domains: table(clocks_table_ptr, [7, 9], DOMAIN_META.len(), false)?,
            progs: table(clock_programming_ptr, [8, 13], PROG_COUNT as usize, false)?,
            naflls: table(nafll_table_ptr, [6, 15], NAFLL_COUNT, true)?,
            adcs: table(adc_table_ptr, [9, 3], ADC_COUNT, true)?,
            controllers: table(freq_controller_table_ptr, [7, 42], NAFLL_COUNT, true)?,
            vf_programs: [0; VF_PROGRAM_COUNT],
        };
        tables.validate()?;
        tables.validate_naflls()?;
        tables.validate_controllers()?;
        tables.vf_programs = tables.vf_program_ids()?;
        Some(tables)
    }

    fn validate(&self) -> Option<()> {
        for domain in self.domains.rows() {
            match domain[0] {
                0 => continue,
                1 | 2 if domain[1] <= domain[2] && domain[2] < PROG_COUNT => {}
                _ => return None,
            }
            if domain[0] == 2
                && (domain[3] >= DOMAIN_COUNT || self.domains.row(domain[3] as usize)[0] != 1)
            {
                return None;
            }
        }
        for row in self.progs.rows() {
            let kind = row[0] & 0xf;
            if kind > 2
                || prog_source(row) > 2
                || (kind < 2 && prog_slaves(row).any(|s| s[0] >= DOMAIN_COUNT && s[0] != 0xff))
            {
                return None;
            }
        }
        (self.adcs.header()[4] >> 4 == 1
            && self.adcs.rows().all(|row| row[0] == 2)
            && valid_adc_ids(self.adcs.rows().map(|row| row[2])))
        .then_some(())
    }

    // Keep the independent validators in separate frames in the kernel build.
    #[inline(never)]
    fn validate_naflls(&self) -> Option<()> {
        // GV100's nine physical AVFS NAFLLs in the stock VBIOS tables.
        const GV100_AVFS_NAFLL_IDS: u16 = 0x05fd;
        if hardware_id_mask(self.naflls.rows().map(|row| row[2])) != GV100_AVFS_NAFLL_IDS {
            return None;
        }
        let mut gpc = false;
        for nafll in self.naflls.rows() {
            gpc |= nafll[1] == 0;
            if nafll[0] != 1
                || nafll[1] >= DOMAIN_COUNT
                || nafll[3] & 3 == 2
                || usize::from(nafll[5]) >= ADC_COUNT
                || nafll[6] != 0xff
                || nafll[7] & 0x1f == 0
                || (usize::from(nafll[10]) >= NAFLL_COUNT && nafll[10] != 0xff)
                || get::u16(nafll, 11)? == 0
                || get::u16(nafll, 13)? == 0
            {
                return None;
            }
        }
        gpc.then_some(())
    }

    #[inline(never)]
    fn validate_controllers(&self) -> Option<()> {
        if get::u16(self.controllers.header(), 4)? == 0 {
            return None;
        }
        for fc in self.controllers.rows() {
            if fc[0] != 1 || fc[1] >= DOMAIN_COUNT || fc[2] > 0x11 || !controller_limits(fc) {
                return None;
            }
        }
        Some(())
    }

    /// Encodes one SET window. ADC requires seven (hardware ID, offset, gain)
    /// tuples. Invalid calibration and short buffers leave the output untouched.
    pub fn encode_set(
        &self,
        group: ClkGroup,
        out: &mut [u8],
        adc_calibration: Option<&[(u8, i8, i8); ADC_COUNT]>,
    ) -> Option<()> {
        let out = out.get_mut(..group.set_window().len)?;
        let calibration = if group == ClkGroup::Adc {
            let pairs = adc_calibration?;
            if !valid_adc_ids(pairs.iter().map(|pair| pair.0))
                || pairs.iter().any(|&(_, off, gain)| {
                    !(-64..=63).contains(&off) || !(-16..=15).contains(&gain)
                })
            {
                return None;
            }
            Some(pairs)
        } else {
            None
        };
        idx::zero(out);
        match group {
            ClkGroup::Domain => encode_domains(&self.domains, &GV100_DOMAINS, out),
            ClkGroup::Prog => self.encode_progs(out),
            ClkGroup::Adc => self.encode_adcs(out, calibration?),
            ClkGroup::Nafll => encode_naflls(&self.naflls, &GV100_DOMAINS, &GV100_LUT, 0, out),
            ClkGroup::VfPoint => self.encode_vf_points(out),
            ClkGroup::FreqController => encode_controllers(&self.controllers, &GV100_DOMAINS, out),
        }
        Some(())
    }

    /// The program that the VBIOS names for the GPC domain.
    pub fn gpc_program(&self) -> usize {
        usize::from(self.vf_programs[0])
    }

    fn vf_program_ids(&self) -> Option<[u8; VF_PROGRAM_COUNT]> {
        let mut ids = [0; VF_PROGRAM_COUNT];
        let mut seen = 0u32;
        let mut count = 0;
        for (domain, row) in self
            .domains
            .rows()
            .enumerate()
            .filter(|(_, row)| row[0] == 1)
        {
            for id in row[1]..=row[2] {
                let prog = self.progs.row(usize::from(id));
                if prog[0] & 0xf == 2
                    || seen & (1 << id) != 0
                    || (prog_source(prog) == 2) != (count == 0)
                    || VF_PROGRAM_DOMAINS.get(count) != Some(&domain)
                    || get::u16(prog, 1)? == 0
                {
                    return None;
                }
                *ids.get_mut(count)? = id;
                seen |= 1 << id;
                count += 1;
            }
        }
        (count == ids.len()).then_some(ids)
    }

    fn encode_progs(&self, out: &mut [u8]) {
        encode_programs(&self.progs, out);
        let mut first = 0;
        for (i, &program) in self.vf_programs.iter().enumerate() {
            let count = if i == 0 { GPC_VF_POINTS } else { 1 };
            set_program_points(out, program, 0, first, count);
            first += count;
        }
    }

    fn encode_adcs(&self, out: &mut [u8], calibration: &[(u8, i8, i8); ADC_COUNT]) {
        encode_adc_devices(&self.adcs, &self.naflls, out);
        for (i, row) in self.adcs.rows().enumerate() {
            let entry = clk_entry(out, ADC_SET, i);
            let &(_, offset, gain) = calibration.iter().find(|pair| pair.0 == row[2]).unwrap();
            entry[0x15] = 1;
            entry[0x18] = offset as u8;
            entry[0x19] = gain as u8;
            entry[0x1c] = 0xff;
        }
    }

    fn encode_vf_points(&self, out: &mut [u8]) {
        write_clk_header(out, ClkGroup::VfPoint, 5, 0xff, VF_COUNT as u8);
        for i in 0..GPC_VF_POINTS {
            voltage_point(out, i, LUT_MIN_UV + i as u32 * LUT_STEP_UV);
        }
        for (i, &program) in self.vf_programs[1..].iter().enumerate() {
            let max_mhz = idx::u16(self.progs.row(usize::from(program)), 1);
            frequency_point(out, GPC_VF_POINTS + i, max_mhz);
        }
    }
}

/// The CLK_DOMAIN set of a clocks table (nvgpu `vbios_clocks_table_1x`), into a zeroed window.
pub(super) fn encode_domains(table: &Table<'_>, chip: &DomainChip, out: &mut [u8]) {
    let mut prog_mask = 0;
    let mut slave_masks = [0u32; DOMAIN_COUNT as usize];
    for (i, row) in table.rows().enumerate() {
        if row[0] != 0 {
            prog_mask |= 1 << i;
        }
        if row[0] == 2 {
            slave_masks[row[3] as usize] |= 1 << i;
        }
    }
    write_clk_header(out, ClkGroup::Domain, 1, 0xff, DOMAIN_COUNT);
    set::u32(out, 0x0c, prog_mask);
    idx::copy(&mut out[0x14..0x16], &table.header()[5..7]);
    set::u16(out, 0x1a, 0xffff);
    out[0x1c] = 0x31;
    out[0x1f] = 1;
    out[0x20] = 1;
    out[0x24] = chip.rails.count_ones() as u8;
    idx::copy(&mut out[0x50..0x60], &chip.aux);
    for (i, row) in table.rows().enumerate() {
        let entry = clk_entry(out, DOMAIN_SET, i);
        let (which, api, aware) = chip.meta[i];
        entry[0] = [3, 5, 6][row[0] as usize];
        set::u32(entry, 4, u32::from(which));
        set::u32(entry, 8, api);
        if row[0] == 0 {
            entry[0x0c] = u8::from(chip.fixed_aware == Some(i));
            idx::copy(&mut entry[0x14..0x16], &row[3..5]);
            continue;
        }
        entry[0x0c] = u8::from(aware);
        entry[0x0d] = if aware {
            1
        } else if i == usize::from(chip.aux[1]) {
            0
        } else {
            2
        };
        entry[0x18] = chip.rails;
        idx::copy(&mut entry[0x1c..0x1e], &row[1..3]);
        entry[0x1e] = if aware { row[8] & 1 } else { 0 };
        entry[0x54] = row[7] & 0xf;
        entry[0x55] = if aware { row[7] >> 4 } else { 0xff };
        if row[0] == 1 {
            idx::copy(&mut entry[0x28..0x2c], &row[3..7]);
            set::u32(entry, 0x5c, slave_masks[i]);
        } else {
            entry[0x59] = row[3];
        }
    }
}

/// The CLK_PROG set of a clock programming table with four slaves and one or two VF entries in each
/// row (nvgpu `vbios_clock_programming_table_1x`), into a zeroed window. No program has points yet:
/// `set_program_points` gives them.
pub(super) fn encode_programs(table: &Table<'_>, out: &mut [u8]) {
    write_clk_header(out, ClkGroup::Prog, 2, 0xff, table.rows().len() as u8);
    out[0x28] = PROG_SLAVE_COUNT as u8;
    out[0x29] = ((table.stride - PROG_VF_OFFSET) / 2) as u8;
    for (i, row) in table.rows().enumerate() {
        let entry = clk_entry(out, PROG_SET, i);
        let kind = row[0] & 0xf;
        let source = prog_source(row);
        entry[0] = [3, 4, 1][kind as usize];
        entry[6] = source;
        idx::copy(&mut entry[8..10], &row[1..3]);
        if source == 0 {
            entry[0x0a] = row[3];
        }
        if kind == 2 {
            continue;
        }
        entry[0x0d] = row[0] >> 7;
        for (rail, vf) in row[PROG_VF_OFFSET..].as_chunks::<2>().0.iter().enumerate() {
            let offset = PROG_VF_ENTRY + rail * PROG_VF_ENTRY_BYTES;
            entry[offset] = vf[0];
            set::u32(entry, offset + 2, u32::MAX);
        }
        for (slave, bios) in prog_slaves(row).enumerate() {
            if kind == 0 {
                let offset = 0x5d + slave * 2;
                idx::copy(&mut entry[offset..offset + 2], &bios[..2]);
            } else {
                let offset = 0x5e + slave * 4;
                entry[offset] = bios[0];
                set::u16(entry, offset + 2, get::u16(bios, 1).unwrap() & 0x3fff);
            }
        }
        // Zero-filled here; on captured GV100 starts, stock `_nv052695rm` copies in
        // `_nv020771rm` (`0x1a87e2..0x1a87f4`) and `_nv020773rm` (`0x1abe43..0x1abe56`)
        // differ at pad offsets `+0x0f`, `+0x63`, `+0x67`, and on some boards `+0x5f`.
    }
}

/// The CLK_ADC_DEVICE set of an ADC table (nvgpu `vin_descriptor_entry_10`), into a zeroed window.
/// The calibration is not in the table: the caller adds it to the rows.
pub(super) fn encode_adc_devices(table: &Table<'_>, naflls: &Table<'_>, out: &mut [u8]) {
    let mask = write_clk_header(out, ClkGroup::Adc, 1, 3, table.rows().len() as u8);
    out[0x0c] = 1; // CLK_ADC_DEVICES_VERSION_10
    out[0x0d] = (table.header()[4] >> 3) & 1;
    set::u32(out, 0x10, mask);
    for (i, row) in table.rows().enumerate() {
        let entry = clk_entry(out, ADC_SET, i);
        entry[0] = row[0];
        entry[4] = row[2];
        entry[7] = 1;
        // The NAFLLs that use this ADC, for the logic or for the SRAM rail.
        let shared = naflls
            .rows()
            .filter(|nafll| nafll[5..7].iter().any(|&adc| usize::from(adc) == i))
            .fold(0, |mask, nafll| mask | 1 << nafll[2]);
        set::u32(entry, 8, shared);
    }
}

/// The CLK_NAFLL set of an FLL table (nvgpu `fll_descriptor_entry_10`), into a zeroed window.
/// `max_min_mhz` is the header's highest minimum clock.
pub(super) fn encode_naflls(
    table: &Table<'_>,
    chip: &DomainChip,
    lut: &Lut,
    max_min_mhz: u16,
    out: &mut [u8],
) {
    let mut domain_masks = [0u32; DOMAIN_COUNT as usize];
    for (i, row) in table.rows().enumerate() {
        domain_masks[row[1] as usize] |= 1 << i;
    }
    // RM _nv014140rm elects the lowest BOARDOBJ slot in each domain.
    let gpc_mask = domain_masks[0];
    #[allow(clippy::manual_isolate_lowest_one)] // Keep the stock low-bit expression.
    let gpc_leader = gpc_mask & gpc_mask.wrapping_neg();
    let leaders = domain_masks[1..]
        .iter()
        .fold(gpc_leader, |mask, &slots| mask | slots.isolate_lowest_one());
    let mask = write_clk_header(out, ClkGroup::Nafll, 1, 1, table.rows().len() as u8);
    let primary = if lut.shared { leaders } else { mask };
    let non_gpc = mask ^ gpc_mask;
    set::u32(out, 0x0c, primary);
    set::u32(out, 0x10, lut.step_uv);
    set::u32(out, 0x14, lut.min_uv);
    out[0x18] = lut.points;
    set::u16(out, 0x1a, max_min_mhz);
    set::u32(out, 0x1c, mask);
    set::u32(out, 0x20, non_gpc);
    for (i, row) in table.rows().enumerate() {
        let entry = clk_entry(out, NAFLL_SET, i);
        entry[0] = row[0];
        entry[4] = row[2];
        entry[5] = row[7] & 0x1f;
        idx::copy(&mut entry[6..8], &row[5..7]);
        if gpc_mask & (1 << i) != 0 {
            entry[8] = lut.gpc_rail;
        }
        idx::copy(&mut entry[0x0a..0x0c], &row[11..13]);
        set::u16(entry, 0x0c, 1);
        set::u32(entry, 0x10, chip.meta[row[1] as usize].1);
        entry[0x14] = row[3] & 3;
        set::u16(entry, 0x16, u16::from((row[3] >> 2) & 0xf));
        entry[0x1c] = 1;
        idx::copy(&mut entry[0x1e..0x20], &row[13..15]);
        let dvco_vfe_idx = if row[9] == 0xff {
            u16::MAX
        } else {
            u16::from(row[9])
        };
        set::u16(entry, 0x20, dvco_vfe_idx);
        entry[0x22] = row[10];
        entry[0x23] = (row[7] >> 5) & 1;
        entry[0x24] = 1;
        let broadcast = if !lut.shared {
            1 << i
        } else if primary & (1 << i) != 0 {
            domain_masks[row[1] as usize]
        } else {
            0
        };
        set::u32(entry, 0x28, broadcast);
    }
}

/// The CLK_FREQ_CONTROLLER set of a controller table (nvgpu `vbios_fct_1x_entry`), into a zeroed
/// window. The rows have 42 bytes, or 34 without the last fields. Two of these fields are 0xff
/// then, as from NVIDIA's driver on a P100 [O].
pub(super) fn encode_controllers(table: &Table<'_>, chip: &DomainChip, out: &mut [u8]) {
    write_clk_header(
        out,
        ClkGroup::FreqController,
        1,
        0xff,
        table.rows().len() as u8,
    );
    set::u32(out, 0x0c, u32::from(get::u16(table.header(), 4).unwrap()));
    out[0x11] = table.header().get(6).map_or(0, |flags| flags & 1);
    for (i, row) in table.rows().enumerate() {
        let entry = clk_entry(out, FC_SET, i);
        entry[0] = row[0];
        entry[5] = row[2];
        entry[6] = row[3] & 3;
        // bDisable at +0x07 starts clear. Falcon 0x2682c reads slowdown at +0x38.
        set::u32(entry, 8, chip.meta[row[1] as usize].1);
        idx::copy(&mut entry[0x0c..0x14], &row[26..34]);
        idx::copy(&mut entry[0x24..0x38], &row[6..26]);
        entry[0x38] = row[4];
        entry[0x39] = row[5] & 1;
        if row.len() < 42 {
            entry[0x3a] = 0xff;
            entry[0x3e] = 0xff;
            continue;
        }
        entry[0x3a] = row[38];
        idx::copy(&mut entry[0x3c..0x3e], &row[39..41]);
        entry[0x3e] = row[34];
        idx::copy(&mut entry[0x40..0x42], &row[35..37]);
    }
}

/// The limits of a frequency controller's row are in order: frequency caps, hysteresis, voltage.
pub(super) fn controller_limits(row: &[u8]) -> bool {
    let [cap_above, cap_below, above, below] = [26, 28, 30, 32].map(|at| idx::u16(row, at) as i16);
    cap_below <= cap_above
        && above >= 0
        && below <= 0
        && idx::u32(row, 18) as i32 <= idx::u32(row, 22) as i32
}

/// Gives the VF entry `rail` of a CLK_PROG row its `count` points from `first` on.
pub(super) fn set_program_points(
    out: &mut [u8],
    program: u8,
    rail: usize,
    first: usize,
    count: usize,
) {
    let entry = clk_entry(out, PROG_SET, usize::from(program));
    let offset = PROG_VF_ENTRY + rail * PROG_VF_ENTRY_BYTES;
    set::u16(entry, offset + 2, first as u16);
    set::u16(entry, offset + 4, (first + count - 1) as u16);
}

/// A CLK_VF_POINT for a voltage: the firmware looks for the frequency.
pub(super) fn voltage_point(out: &mut [u8], index: usize, uv: u32) {
    let entry = clk_entry(out, VF_SET, index);
    entry[0] = 3;
    set::u32(entry, 8, uv);
}

/// A CLK_VF_POINT for a frequency: the firmware looks for the voltage.
pub(super) fn frequency_point(out: &mut [u8], index: usize, mhz: u16) {
    let entry = clk_entry(out, VF_SET, index);
    entry[0] = 2;
    set::u16(entry, 6, mhz);
}

fn prog_source(row: &[u8]) -> u8 {
    (row[0] >> 4) & 7
}

pub(super) fn write_clk_header(
    out: &mut [u8],
    group: ClkGroup,
    kind: u8,
    tag: u8,
    count: u8,
) -> u32 {
    let mask = u32::MAX >> (32 - count.min(32));
    write_boardobjgrp_e32_header(out, group as u8, count, mask);
    // E255 and E512 share the prefix and extend the E32 object mask.
    out[0] = kind;
    out[1] = tag;
    for offset in (32..usize::from(count)).step_by(8) {
        out[8 + offset / 8] = u8::MAX >> (8 - (usize::from(count) - offset).min(8));
    }
    mask
}

pub(super) fn clk_entry(out: &mut [u8], window: ClkWindow, index: usize) -> &mut [u8] {
    let offset = window.header + index * window.entry;
    &mut out[offset..offset + window.entry]
}

fn prog_slaves(row: &[u8]) -> core::slice::Iter<'_, [u8; PROG_SLAVE_BYTES]> {
    row[PROG_BASE_BYTES..PROG_VF_OFFSET].as_chunks().0.iter()
}

// Both the VBIOS table and the calibration array contain exactly seven entries.
fn valid_adc_ids(ids: impl Iterator<Item = u8>) -> bool {
    const GV100_ADC_IDS: u16 = 0x1f9; // SHARED (0) and GPC0..5 (3..=8)
    hardware_id_mask(ids) == GV100_ADC_IDS
}

// Callers compare against a mask with exactly as many set bits as input rows,
// so an out-of-range or repeated ID always leaves a required bit clear.
fn hardware_id_mask(ids: impl Iterator<Item = u8>) -> u16 {
    ids.fold(0u16, |mask, id| {
        mask | 1u16.checked_shl(u32::from(id)).unwrap_or(0)
    })
}

#[cfg(test)]
#[path = "pmu_clk_groups_tests.rs"]
pub(super) mod tests;
