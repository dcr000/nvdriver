//! The clock records of a Tesla P100 (GP100) for NVIDIA's signed PMU firmware 580.178.04, from the
//! card's own VBIOS.
//!
//! The firmware moves the clocks and looks up the voltage for them, but it has to be given the
//! VBIOS tables first, as board object groups of the CLK unit:
//!
//! | class | group | VBIOS table |
//! |---|---|---|
//! | 1 | clock domains | BIT `C` +0x08 |
//! | 2 | clock programs | BIT `C` +0x0c |
//! | 5 | points of the voltage curves | none, made from the programs |
//!
//! The rows have the same layout as GV100's, so `pmu_clk_groups` writes them. This file has what is
//! different on GP100:
//! - The ten domains are in another order (HAL 1) and are the doubled ("2x") clocks. Order and
//!   domain bits are those of NVIDIA's driver on two P100s (`nvml_ctrl::clk_domains_info_gp100`)
//!   [O].
//! - There are two voltage rails, the core and the SRAM. A program has a voltage equation for each,
//!   and each has points of its own.
//!
//! The internal clock IDs are nvgpu's (`CLKWHICH_*`, `include/nvgpu/pmu/clk/clk.h`), with two
//! exceptions. GPC2CLK is 0x0d as on GP107 (#332); nvgpu has 17 there. LTC2CLK is 0x15, and no open
//! source has it: NVIDIA's driver 580.178.04 sent two P100s this ID [O].
//!
//! nvgpu is here OE4T/linux-nvgpu (MIT). The clock IDs are from its branch `patches-rel-36`, the
//! rows of the VBIOS and of the records from the older `l4t/l4t-r32.7.4`.
//!
//! This builds bytes. It sends nothing and reads and writes no register. A table that is not as
//! expected gives an error, and no program without an FLL goes above a P0 maximum: see
//! `ClkRecords::new`.

use super::{
    gp100_clock_domains::{GPC2CLK, HUB2CLK, LTC2CLK, MCLK, SYS2CLK, UNITS_HEADER, XBAR2CLK},
    gp100_clock_plan::P0_LEVEL,
    gp100_clock_tables::{
        ClockProgram, DOMAIN_BYTES, DOMAIN_COUNT, FIXED, MASTER, MASTER_RATIO, MASTER_TABLE,
        PROGRAM_BYTES, PROGRAM_SLAVE, SLAVE, SOURCE_FLL,
    },
    gp100_perf_tables::Pstate,
    gp100_vbios_tables::{self as vbios, Error, Gp100Rom, Gp100Tables},
    pmu_clk_groups::{
        aux_domains, clk_entry, encode_domains, encode_programs, frequency_point,
        set_program_points, voltage_point, write_clk_header, ClkGroup, DomainChip, Table,
    },
};
use crate::le::{idx, set};

const NVDCLK: u32 = 0x10_0000;
const PWRCLK: u32 = 0x8_0000;
const DISPCLK: u32 = 0x40;
const PCIEGENCLK: u32 = 0x20_0000;

const DOMAINS: DomainChip = DomainChip {
    meta: [
        (0x0d, GPC2CLK, true),
        (0x0e, XBAR2CLK, true),
        (0x15, LTC2CLK, true),
        (0x05, MCLK, false),
        (0x0f, SYS2CLK, true),
        (0x10, HUB2CLK, false),
        (0x14, NVDCLK, false),
        (0x13, PWRCLK, false),
        (0x07, DISPCLK, false),
        (0x1a, PCIEGENCLK, false),
    ],
    aux: aux_domains(0, 3),
    fixed_aware: None,
    rails: 3,
};

/// Usage and master of each domain in NVIDIA's answer. Another table is not a P100's.
const USAGE: [(u8, Option<u8>); DOMAIN_COUNT] = [
    (MASTER, None),
    (SLAVE, Some(0)),
    (SLAVE, Some(0)),
    (FIXED, None),
    (SLAVE, Some(0)),
    (SLAVE, Some(8)),
    (FIXED, None),
    (FIXED, None),
    (MASTER, None),
    (FIXED, None),
];

/// The voltages of an FLL's lookup table, from NVIDIA's answer about the nine FLLs of a P100 [O]:
/// 80 steps of 10 mV from 450 mV on.
const LUT_POINTS: usize = (UNITS_HEADER[2].1 >> 24) as usize;
const LUT_STEP_UV: u32 = UNITS_HEADER[3].1;
const LUT_MIN_UV: u32 = UNITS_HEADER[4].1;

/// Whether the record of this program has the three words about smoothing the curve.
fn has_smoothing(program: &ClockProgram) -> bool {
    program.source == SOURCE_FLL && program.kind != PROGRAM_SLAVE
}

/// The highest step in MHz between two points of an FLL program's curve: the voltage step of the
/// lookup table times the ramp rate, which has 12 bits behind the point, rounded down. The formula
/// is the one for later chips in a newer nvgpu: `clkVfRelInModel10Construct_4X_RATIO_VOLT` in
/// `common/pmu/clk/clk_vf_rel.c` of LineageOS/android_kernel_nvidia_nvgpu (blob 49e56987e638,
/// "GPL-2.0-only OR MIT", used under MIT). The result is the word that NVIDIA's driver sent to two
/// P100s [O]. `None` for more than 16 bits, which is an error there too (`-EOVERFLOW`).
fn max_step_mhz(program: &ClockProgram) -> Option<u16> {
    let ramp_rate = u64::from(idx::u32(&program.reserved, 4));
    u16::try_from((u64::from(LUT_STEP_UV) * ramp_rate) >> 12).ok()
}

/// Why there is no record. The output is then untouched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// A VBIOS table is not where the parsed one was.
    Table(Error),
    /// The P-state table has no P0.
    NoP0,
    /// This domain has another usage or master than a P100's, or a fixed clock that is not P0's.
    Domain(u8),
    /// This program belongs to two domains, it has no voltage equation for one of the rails, it
    /// goes above a P0 maximum, or its ramp rate is too high: see `max_step_mhz`.
    Program(u8),
    /// The programs give no point, or more than a group holds (their number).
    Points(usize),
    /// The output is shorter than the group's window.
    Buffer,
}

/// The points of one program on one rail.
struct Curve<'a> {
    program: &'a ClockProgram,
    rail: usize,
    first: usize,
    count: usize,
}

/// The checked clock tables of one card.
pub struct ClkRecords<'a> {
    tables: &'a Gp100Tables<'a>,
    domains: Table<'a>,
    programs: Table<'a>,
}

impl<'a> ClkRecords<'a> {
    /// `tables` are the parsed tables of `rom`: the parsers have checked every row and every index
    /// from one table into another. This adds what the records need:
    /// - The domains are a P100's, and each program belongs to one of them.
    /// - A fixed clock, and so the memory clock, is the only one that P0 allows.
    /// - The programs without an FLL, and the clocks they give to their slaves, end at the P0
    ///   maximum.
    /// - Each program of a master has a voltage equation for both rails. Without one the firmware
    ///   would get no curve for that rail.
    ///
    /// An FLL program ends where its voltage curve ends. That is not a request, and it is passed on
    /// as it is: the clock that is asked for later has to be inside P0.
    pub fn new(rom: &Gp100Rom<'a>, tables: &'a Gp100Tables<'a>) -> Result<Self, Refused> {
        let records = Self::unchecked(rom, tables)?;
        let p0 = tables.pstates.by_level(P0_LEVEL).ok_or(Refused::NoP0)?;
        records.check_domains(p0)?;
        records.check_programs(p0)?;
        // The group's object count is a byte.
        let points = records.point_count();
        if points == 0 || points > usize::from(u8::MAX) {
            return Err(Refused::Points(points));
        }
        Ok(records)
    }

    /// The rows of the tables, without the checks of `new`.
    fn unchecked(rom: &Gp100Rom<'a>, tables: &'a Gp100Tables<'a>) -> Result<Self, Refused> {
        let raw = |table, pointer, stride, count| {
            let bytes = rom.clock_table(table, pointer).map_err(Refused::Table)?;
            Table::checked(bytes, stride, count).ok_or(Refused::Table(Error::Truncated(table)))
        };
        let programs = tables.clocks.programs.programs().len();
        Ok(Self {
            tables,
            domains: raw(vbios::Table::ClockDomains, 0x08, DOMAIN_BYTES, DOMAIN_COUNT)?,
            programs: raw(vbios::Table::ClockPrograms, 0x0c, PROGRAM_BYTES, programs)?,
        })
    }

    fn check_domains(&self, p0: &Pstate) -> Result<(), Refused> {
        let domains = self.tables.clocks.domains.domains();
        for ((domain, bounds), usage) in domains.iter().zip(&p0.clocks).zip(USAGE) {
            let fixed = domain.fixed_mhz.is_none_or(|mhz| {
                [bounds.min_mhz, bounds.nominal_mhz, bounds.max_mhz]
                    .iter()
                    .all(|&bound| bound == mhz)
            });
            if (domain.usage, domain.master) != usage || !fixed {
                return Err(Refused::Domain(domain.index));
            }
        }
        Ok(())
    }

    fn check_programs(&self, p0: &Pstate) -> Result<(), Refused> {
        let domains = &self.tables.clocks.domains;
        let max_mhz = |domain: u8| {
            p0.clocks
                .get(usize::from(domain))
                .map_or(0, |bounds| bounds.max_mhz)
        };
        for domain in domains.domains() {
            for program in self.programs_of(domain.programs) {
                let owned = domains
                    .owner(program.index)
                    .is_some_and(|owner| owner.index == domain.index);
                let fll = program.source == SOURCE_FLL;
                let slaves = program.slaves.iter().all(|slave| {
                    let param = u32::from(slave.param);
                    let limit = u32::from(max_mhz(slave.domain));
                    let fits = match program.kind {
                        // In percent: no slave is faster than its master.
                        MASTER_RATIO => {
                            let mhz = u32::from(program.max_mhz) * param / 100;
                            param <= 100 && (fll || mhz <= limit)
                        }
                        MASTER_TABLE => param <= limit,
                        _ => false,
                    };
                    slave.domain == u8::MAX || fits
                });
                let above = !fll && program.max_mhz > max_mhz(domain.index);
                let curves = domain.usage != MASTER
                    || program.vf.iter().all(|vf| vf.vfe_equation != u8::MAX);
                let step = !has_smoothing(program) || max_step_mhz(program).is_some();
                if !owned || !slaves || above || !curves || !step {
                    return Err(Refused::Program(program.index));
                }
            }
        }
        Ok(())
    }

    fn programs_of(&self, range: Option<(u8, u8)>) -> impl Iterator<Item = &'a ClockProgram> {
        let programs = self.tables.clocks.programs.programs();
        range
            .and_then(|(first, last)| programs.get(usize::from(first)..=usize::from(last)))
            .unwrap_or_default()
            .iter()
    }

    /// The voltage curves in the order of their points: by master domain, program and rail. An FLL
    /// program has a point for each voltage of the lookup table, any other one for its clock.
    fn curves(&self) -> impl Iterator<Item = Curve<'a>> + '_ {
        let mut first = 0;
        self.tables
            .clocks
            .domains
            .domains()
            .iter()
            .filter(|domain| domain.usage == MASTER)
            .flat_map(move |domain| self.programs_of(domain.programs))
            .flat_map(|program| (0..program.vf.len()).map(move |rail| (program, rail)))
            .map(move |(program, rail)| {
                let count = if program.source == SOURCE_FLL {
                    LUT_POINTS
                } else {
                    1
                };
                first += count;
                Curve {
                    program,
                    rail,
                    first: first - count,
                    count,
                }
            })
    }

    fn point_count(&self) -> usize {
        self.curves().map(|curve| curve.count).sum()
    }

    /// Class 1.
    pub fn domains(&self, out: &mut [u8]) -> Result<(), Refused> {
        let out = window(ClkGroup::Domain, out)?;
        encode_domains(&self.domains, &DOMAINS, out);
        Ok(())
    }

    /// Class 2. The FLL program of a master has three words more, at +0x50, which nvgpu names in
    /// the record and leaves at 0. NVIDIA's driver sent these to two P100s [O]:
    /// - `base_vfsmooth_volt_uv` and `max_vf_ramprate`: bytes 5 to 12 of the VBIOS row, unchanged.
    ///   nvgpu calls them `rsvd` and `rsvd1` there.
    /// - `max_freq_stepsize_mhz`: see `max_step_mhz`.
    ///
    /// A slave's record has no such fields. Padding stays 0, NVIDIA's driver does not clear it [O]
    /// (stock divergence SD-291): the second byte of a VF entry, and the one after the domain in a
    /// slave entry.
    pub fn programs(&self, out: &mut [u8]) -> Result<(), Refused> {
        let out = window(ClkGroup::Prog, out)?;
        encode_programs(&self.programs, out);
        for program in self.tables.clocks.programs.programs() {
            if has_smoothing(program) {
                // `new` has refused a program without a step.
                let step = max_step_mhz(program).ok_or(Refused::Program(program.index))?;
                let index = usize::from(program.index);
                let entry = clk_entry(out, ClkGroup::Prog.set_window(), index);
                idx::copy(&mut entry[0x50..0x58], &program.reserved);
                set::u32(entry, 0x58, step.into());
            }
        }
        for curve in self.curves() {
            set_program_points(
                out,
                curve.program.index,
                curve.rail,
                curve.first,
                curve.count,
            );
        }
        Ok(())
    }

    /// Class 5. A point does not say which rail it is for: only the VF entries of the programs do.
    /// NVIDIA's driver sent two P100s these 168 points in this order, with byte 4 at 0 on both
    /// rails [O].
    pub fn points(&self, out: &mut [u8]) -> Result<(), Refused> {
        let out = window(ClkGroup::VfPoint, out)?;
        write_clk_header(out, ClkGroup::VfPoint, 5, 0xff, self.point_count() as u8);
        for curve in self.curves() {
            for n in 0..curve.count {
                if curve.program.source == SOURCE_FLL {
                    voltage_point(out, curve.first + n, LUT_MIN_UV + n as u32 * LUT_STEP_UV);
                } else {
                    frequency_point(out, curve.first + n, curve.program.max_mhz);
                }
            }
        }
        Ok(())
    }
}

/// The zeroed window of a group in `out`.
fn window(group: ClkGroup, out: &mut [u8]) -> Result<&mut [u8], Refused> {
    let out = out
        .get_mut(..group.set_window().len)
        .ok_or(Refused::Buffer)?;
    idx::zero(out);
    Ok(out)
}

#[cfg(test)]
#[path = "gp100_clk_records_tests.rs"]
mod tests;
