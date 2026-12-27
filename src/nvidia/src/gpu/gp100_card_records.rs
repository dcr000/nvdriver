// SPDX-License-Identifier: MIT
//! All that [`start_list`](super::gp100_secure_boot::start_list) tells the PMU's firmware about one
//! Tesla P100 (GP100): the records that `gp100_perf_records`, `gp100_volt_records` and
//! `gp100_clk_records` make of its VBIOS, and the three small things of `gp100_board_records`.
//!
//! This builds bytes. It reads no register and sends nothing.

use super::{
    gp100_board_records::{self as board, VinError, VinFuses, LIMIT_BYTES, PIN_BYTES, VINS},
    gp100_clk_records::{self as clk, ClkRecords, VinCalibration},
    gp100_perf_records::{self as perf, PerfGroup, PerfRecords},
    gp100_secure_boot::{
        start_list::{Group, Records, UNIT_PERF},
        Error,
    },
    gp100_vbios_tables::{self as vbios, Gp100Rom, Gp100Tables},
    gp100_volt_records::{self as volt, VoltRecords},
    pmu_clk_groups::{ClkGroup, UNIT_CLK},
};

/// Why there are no records for this card. It never has a fuse word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    Table(vbios::Error),
    Fuses(VinError),
    Perf(perf::Refused),
    Volt(volt::Refused),
    Clk(clk::Refused),
}

/// The place for what [`CardRecords::new`] calculates before the list is sent. It is the caller's,
/// because the module has little stack, and all zeros is a valid value of it.
pub struct BoardParts {
    pins: [u8; PIN_BYTES],
    limits: [u8; LIMIT_BYTES],
    calibration: [VinCalibration; VINS],
}

impl BoardParts {
    pub const EMPTY: Self = Self {
        pins: [0; PIN_BYTES],
        limits: [0; LIMIT_BYTES],
        calibration: [VinCalibration {
            id: 0,
            slope: 0,
            intercept: 0,
        }; VINS],
    };
}

/// Who writes a group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Writer {
    Perf(PerfGroup),
    Volt(volt::Group),
    Clk(ClkGroup),
}

const CLK_GROUPS: [ClkGroup; 6] = [
    ClkGroup::Domain,
    ClkGroup::Prog,
    ClkGroup::Adc,
    ClkGroup::Nafll,
    ClkGroup::VfPoint,
    ClkGroup::FreqController,
];

impl Writer {
    fn all() -> impl Iterator<Item = Self> {
        let perf = PerfGroup::ALL.into_iter().map(Self::Perf);
        let volt = volt::Group::ALL.into_iter().map(Self::Volt);
        perf.chain(volt)
            .chain(CLK_GROUPS.into_iter().map(Self::Clk))
    }

    /// The group as the list names it.
    fn group(self) -> Group {
        let (unit, class, offset, bytes) = match self {
            Self::Perf(group) => {
                let window = group.window();
                (UNIT_PERF, window.class, window.surface, window.region)
            }
            Self::Volt(group) => {
                let region = group.region();
                (region.unit, region.class, region.offset, region.size)
            }
            Self::Clk(group) => {
                let window = group.set_window();
                let (offset, bytes) = (window.offset as u32, window.len as u32);
                (UNIT_CLK, group as u8, offset, bytes)
            }
        };
        Group {
            unit,
            class,
            offset,
            bytes,
        }
    }

    /// Unit, class and window have to be the same: records in another window would be another
    /// group's.
    fn of(group: Group) -> Option<Self> {
        Self::all().find(|writer| writer.group() == group)
    }
}

/// The checked records of one card.
pub struct CardRecords<'a> {
    perf: PerfRecords<'a>,
    volt: VoltRecords<'a, 'a>,
    clk: ClkRecords<'a>,
    board: &'a BoardParts,
}

impl<'a> CardRecords<'a> {
    /// `tables` are the parsed tables of `rom`, and `fuses` are of the same card. After an error
    /// `board` means nothing.
    pub fn new(
        rom: &Gp100Rom<'a>,
        tables: &'a Gp100Tables<'a>,
        fuses: &VinFuses,
        board: &'a mut BoardParts,
    ) -> Result<Self, Refused> {
        board::pins(rom, &mut board.pins).map_err(Refused::Table)?;
        board::limits(tables.voltage.rails(), &tables.vfe, &mut board.limits)
            .map_err(Refused::Table)?;
        fuses
            .calibration(&tables.clocks.vins, &mut board.calibration)
            .map_err(Refused::Fuses)?;
        Ok(Self {
            perf: PerfRecords::new(rom, tables).map_err(Refused::Perf)?,
            volt: VoltRecords::from_tables(rom, tables).map_err(Refused::Volt)?,
            clk: ClkRecords::new(rom, tables).map_err(Refused::Clk)?,
            board,
        })
    }

    fn clk(&self, group: ClkGroup, window: &mut [u8]) -> Result<(), clk::Refused> {
        match group {
            ClkGroup::Domain => self.clk.domains(window),
            ClkGroup::Prog => self.clk.programs(window),
            ClkGroup::Adc => self.clk.vins(&self.board.calibration, window),
            ClkGroup::Nafll => self.clk.flls(window),
            ClkGroup::VfPoint => self.clk.points(window),
            ClkGroup::FreqController => self.clk.controllers(window),
        }
    }
}

impl Records for CardRecords<'_> {
    fn write(&self, group: Group, window: &mut [u8]) -> Result<(), Error> {
        let written = match Writer::of(group).ok_or(Error::Firmware)? {
            Writer::Perf(group) => self.perf.write(group, window).is_ok(),
            Writer::Volt(group) => self.volt.write(group, window).is_ok(),
            Writer::Clk(group) => self.clk(group, window).is_ok(),
        };
        written.then_some(()).ok_or(Error::Firmware)
    }

    fn pins(&self) -> &[u8; PIN_BYTES] {
        &self.board.pins
    }

    fn limits(&self) -> &[u8; LIMIT_BYTES] {
        &self.board.limits
    }
}

#[cfg(test)]
#[path = "gp100_card_records_tests.rs"]
mod tests;
