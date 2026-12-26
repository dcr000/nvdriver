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
//! | 3 | VINs, the voltage sensors (ADCs) of the FLLs | BIT `C` +0x14, and calibration fuses |
//! | 4 | FLLs | BIT `C` +0x10 |
//! | 5 | points of the voltage curves | none, made from the programs |
//! | 6 | frequency controllers of the FLLs | BIT `C` +0x18 |
//!
//! The rows have the same layout as GV100's, so `pmu_clk_groups` writes them. This file has what is
//! different on GP100:
//! - The ten domains are in another order (HAL 1) and are the doubled ("2x") clocks. Order and
//!   domain bits are those of NVIDIA's driver on two P100s (`nvml_ctrl::clk_domains_info_gp100`)
//!   [O].
//! - There are two voltage rails, the core and the SRAM. A program has a voltage equation for each,
//!   and each has points of its own. An FLL has a VIN on each.
//!
//! The internal clock IDs are nvgpu's (`CLKWHICH_*`, `include/nvgpu/pmu/clk/clk.h`), with two
//! exceptions. GPC2CLK is 0x0d as on GP107 (#332); nvgpu has 17 there. LTC2CLK is 0x15, and no open
//! source has it: NVIDIA's driver 580.178.04 sent two P100s this ID [O].
//!
//! The caller gives the calibration of the VINs. It is in fuses, and no open source names their
//! registers for GP100.
//!
//! nvgpu is here OE4T/linux-nvgpu (MIT). The clock IDs are from its branch `patches-rel-36`, the
//! rows of the VBIOS and of the records from the older `l4t/l4t-r32.7.4`.
//!
//! This builds bytes. It sends nothing and reads and writes no register. A table that is not as
//! expected gives an error, and no program without an FLL goes above a P0 maximum: see
//! `ClkRecords::new`.

use super::{
    gp100_clock_domains::{
        GPC2CLK, HUB2CLK, LTC2CLK, MCLK, SYS2CLK, UNITS, UNITS_HEADER, XBAR2CLK,
    },
    gp100_clock_plan::{clock_of, CLOCKS, P0_LEVEL},
    gp100_clock_tables::{
        ClockProgram, DOMAIN_BYTES, DOMAIN_COUNT, FIXED, FLL_BYTES, MASTER, MASTER_RATIO,
        MASTER_TABLE, PROGRAM_BYTES, PROGRAM_SLAVE, SLAVE, SOURCE_FLL, VIN_BYTES,
    },
    gp100_perf_tables::Pstate,
    gp100_vbios_tables::{self as vbios, Error, Gp100Rom, Gp100Tables},
    pmu_clk_groups::{
        aux_domains, clk_entry, controller_limits, encode_adc_devices, encode_controllers,
        encode_domains, encode_naflls, encode_programs, frequency_point, set_program_points,
        voltage_point, write_clk_header, ClkGroup, DomainChip, Lut, Table,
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
/// 80 steps of 10 mV from 450 mV on. That each FLL sets its own table, and rail 1 for the GPC ones,
/// is from the records that NVIDIA's driver sent to two P100s [O]. Why it is rail 1 is not known:
/// the voltage selection in the VBIOS is 0 for all nine.
const LUT: Lut = Lut {
    min_uv: UNITS_HEADER[4].1,
    step_uv: UNITS_HEADER[3].1,
    points: (UNITS_HEADER[2].1 >> 24) as u8,
    shared: false,
    gpc_rail: 1,
};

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
    u16::try_from((u64::from(LUT.step_uv) * ramp_rate) >> 12).ok()
}

/// Why there is no record. The output is then untouched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// A VBIOS table is not where the parsed one was, or the controllers have no sampling period.
    Table(Error),
    /// The P-state table has no P0.
    NoP0,
    /// This domain has another usage or master than a P100's, a fixed clock that is not P0's, or
    /// FLL programs and no FLL.
    Domain(u8),
    /// This program belongs to two domains, it has no voltage equation for one of the rails, it
    /// goes above a P0 maximum, or its ramp rate is too high: see `max_step_mhz`.
    Program(u8),
    /// The programs give no point, or more than a group holds (their number).
    Points(usize),
    /// The table does not have a P100's nine FLLs but this number.
    Flls(u8),
    /// This FLL is behind a gap in the table, on another domain than its ID says, or has a voltage
    /// selection or a cutoff clock that no known table has.
    Fll(u8),
    /// This VIN is behind a gap in the table, or it has no calibration, two, or a slope of 0.
    Vin(u8),
    /// The number of calibrations is not the number of VINs.
    Calibrations(usize),
    /// This controller is behind a gap in the table, or it has limits in the wrong order, or extra
    /// bytes whose place in the record is not known: see `ClkRecords::controllers`.
    Controller(u8),
    /// The output is shorter than the group's window.
    Buffer,
}

/// The calibration of a VIN, as the firmware takes it (nvgpu `vin_device_v10`): not the fuse words,
/// but the slope and intercept that nvgpu calculates from them for GP106
/// (`gp106_fuse_read_vin_cal_slope_intercept_fuse` in `common/fuse/fuse_gp106.c`).
#[derive(Clone, Copy, Default)]
pub struct VinCalibration {
    /// `Vin::device_id`.
    pub id: u8,
    pub slope: u32,
    pub intercept: u32,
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
    flls: Table<'a>,
    vins: Table<'a>,
    controllers: Table<'a>,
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
    /// - FLLs, VINs and controllers have no gaps, so a row's number is its object's number. There
    ///   are nine FLLs, and each is on the domain that its ID says.
    ///
    /// An FLL program ends where its voltage curve ends. That is not a request, and it is passed on
    /// as it is: the clock that is asked for later has to be inside P0.
    pub fn new(rom: &Gp100Rom<'a>, tables: &'a Gp100Tables<'a>) -> Result<Self, Refused> {
        let records = Self::unchecked(rom, tables)?;
        let p0 = tables.pstates.by_level(P0_LEVEL).ok_or(Refused::NoP0)?;
        records.check_domains(p0)?;
        records.check_programs(p0)?;
        records.check_flls()?;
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
        let clocks = &tables.clocks;
        let programs = clocks.programs.programs().len();
        let controllers = &clocks.controllers;
        Ok(Self {
            tables,
            domains: raw(vbios::Table::ClockDomains, 0x08, DOMAIN_BYTES, DOMAIN_COUNT)?,
            programs: raw(vbios::Table::ClockPrograms, 0x0c, PROGRAM_BYTES, programs)?,
            flls: raw(
                vbios::Table::Fll,
                0x10,
                FLL_BYTES,
                clocks.flls.count().into(),
            )?,
            vins: raw(
                vbios::Table::Vin,
                0x14,
                VIN_BYTES,
                clocks.vins.count().into(),
            )?,
            controllers: raw(
                vbios::Table::FreqControllers,
                0x18,
                controllers.stride.into(),
                controllers.count().into(),
            )?,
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

    fn check_flls(&self) -> Result<(), Refused> {
        let clocks = &self.tables.clocks;
        for domain in clocks.domains.domains() {
            if clocks.programs.domain_source(domain) == Some(SOURCE_FLL)
                && clocks.flls.count_on(domain.index) == 0
            {
                return Err(Refused::Domain(domain.index));
            }
        }
        for (index, fll) in clocks.flls.flls().enumerate() {
            // ID 9 is all GPCs together (nvgpu `CTRL_CLK_FLL_ID_GPCS`). A P100 has an FLL for each
            // of its six.
            let clock = DOMAINS.meta.get(usize::from(fll.domain)).map(|d| d.1);
            if usize::from(fll.index) != index
                || clock != Some(CLOCKS[clock_of(fll)])
                || fll.device_id > 8
                || fll.lut_params & 3 == 2
                || fll.ffr_cutoff_mhz == 0
            {
                return Err(Refused::Fll(fll.index));
            }
        }
        // The parser refuses an ID that comes twice, so nine FLLs are the six GPCs, XBAR, LTC and
        // SYS.
        if usize::from(clocks.flls.count()) != UNITS.len() {
            return Err(Refused::Flls(clocks.flls.count()));
        }
        for (index, vin) in clocks.vins.vins().enumerate() {
            if usize::from(vin.index) != index {
                return Err(Refused::Vin(vin.index));
            }
        }
        for ((index, controller), row) in clocks
            .controllers
            .controllers()
            .enumerate()
            .zip(self.controllers.rows())
        {
            // The bytes after the 34th, see `controllers`.
            let [first, a, b, c, second, d, e, f] = controller.extra;
            let known = first == second && a | b | c | d | e | f == 0;
            if usize::from(controller.index) != index || !controller_limits(row) || !known {
                return Err(Refused::Controller(controller.index));
            }
        }
        if clocks.controllers.sampling_period_ms == 0 {
            let table = vbios::Table::FreqControllers;
            return Err(Refused::Table(Error::Header(table)));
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
    /// program has a point for each voltage of the lookup table, any other one for its clock: the
    /// parser refuses a program with a frequency step, which would have more.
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
                    usize::from(LUT.points)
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

    /// Class 3. `calibration` has one entry for each VIN of the table, in any order. Byte 5 of a
    /// record is the number in the VIN's own VBIOS row: 0 for the core rail, 1 for the SRAM rail.
    /// NVIDIA's driver sent two P100s the same [O]. It is not from nvgpu, whose `clk_vin.c` has one
    /// number for every VIN: voltage domain 1 in `l4t/l4t-r32.7.4`, rail index 0 in
    /// `patches-rel-36`.
    pub fn vins(&self, calibration: &[VinCalibration], out: &mut [u8]) -> Result<(), Refused> {
        let vins = &self.tables.clocks.vins;
        if calibration.len() != usize::from(vins.count()) {
            return Err(Refused::Calibrations(calibration.len()));
        }
        for vin in vins.vins() {
            let mut own = calibration.iter().filter(|c| c.id == vin.device_id);
            if own.next().is_none_or(|c| c.slope == 0) || own.next().is_some() {
                return Err(Refused::Vin(vin.index));
            }
        }
        let out = window(ClkGroup::Adc, out)?;
        encode_adc_devices(&self.vins, &self.flls, out);
        for vin in vins.vins() {
            let entry = clk_entry(out, ClkGroup::Adc.set_window(), usize::from(vin.index));
            entry[5] = vin.volt_domain;
            if let Some(own) = calibration.iter().find(|c| c.id == vin.device_id) {
                set::u32(entry, 0x18, own.slope);
                set::u32(entry, 0x1c, own.intercept);
            }
        }
        Ok(())
    }

    /// Class 4.
    pub fn flls(&self, out: &mut [u8]) -> Result<(), Refused> {
        let out = window(ClkGroup::Nafll, out)?;
        let max_min_mhz = self.tables.clocks.flls.max_min_freq_mhz;
        encode_naflls(&self.flls, &DOMAINS, &LUT, max_min_mhz, out);
        Ok(())
    }

    /// Class 6. The rows of one known VBIOS (86.00.4d) have eight bytes more than nvgpu's: a byte
    /// and a word at 34, and again at 38. On GV100 the byte at 38 goes to 0x3a and the one at 34 to
    /// 0x3e. #332 has them the other way round for GP107. The P100 with this VBIOS does not show
    /// which is right: in each of its rows the two bytes are the same and the words are 0 [O]. So
    /// `new` refuses a row if its two bytes differ, or if one of its two words is not 0. A row of
    /// 34 bytes (86.00.41) has 0xff for the two bytes in the record.
    pub fn controllers(&self, out: &mut [u8]) -> Result<(), Refused> {
        let out = window(ClkGroup::FreqController, out)?;
        encode_controllers(&self.controllers, &DOMAINS, out);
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
                    voltage_point(out, curve.first + n, LUT.min_uv + n as u32 * LUT.step_uv);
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
pub(super) mod tests;
