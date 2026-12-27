//! Three small things that NVIDIA's signed PMU firmware 580.178.04 wants to know about a Tesla P100
//! (GP100) board, besides the board object groups of its VBIOS tables:
//!
//! | what | request | from |
//! |---|---|---|
//! | what each GPIO line is for | PMGR (unit 0x18) function 4 | DCB GPIO table |
//! | the equations of the voltage rails' limits | PERF (0x13) function 13 | voltage rail table |
//! | slope and intercept of the voltage sensors | CLK (0xd) class 3 | nine fuse words |
//!
//! `[O]` is what NVIDIA's driver 580.178.04 sent to two Tesla P100 PCIe 16 GB. The results of this
//! file are equal to it on both.
//!
//! nvgpu is here OE4T/linux-nvgpu, branch `l4t/l4t-r32.7.4` (MIT).
//!
//! This builds bytes and reads nine fuse registers. It sends nothing and writes no register.

use super::{
    bar0_poll::is_pri_fault_word,
    gp100_clk_records::VinCalibration,
    gp100_clock_tables::VinTable,
    gp100_perf_tables::Vfe,
    gp100_vbios_tables::{Error, Gp100Rom, Table},
    gp100_voltage::{gpio_rows, VoltageRail, GPIO_LINES},
    registers::RegisterIo,
};
use crate::le::{idx, set};
use nv_rs_abi::NvStatus;

/// Three bytes for each GPIO line. The functions of this file fill a place of the caller's, because
/// the module has little stack. After an error it means nothing.
pub const PIN_BYTES: usize = 3 * GPIO_LINES as usize;
/// A mask of the slots in use, then 16 slots.
pub const LIMIT_BYTES: usize = 4 + 16 * LIMIT_SLOT;
const LIMIT_SLOT: usize = 32;

/// DCB function code of a row that is not in use (Nouveau `DCB_GPIO_UNUSED`).
const GPIO_UNUSED: u8 = 0xff;

/// What each GPIO line of the board is for. Its three bytes are how the line is driven for a
/// logical 0 and 1, the number of its input function, and its output function: the fields that
/// Nouveau's `gf119_gpio_reset` (`nvkm/subdev/gpio/gf119.c`, MIT) takes from the same row. A line
/// that the table does not name has three zeros. The request has the number of lines before them.
/// That these bytes go to the firmware in this order is [O].
pub fn pins(rom: &Gp100Rom<'_>, out: &mut [u8; PIN_BYTES]) -> Result<(), Error> {
    idx::zero(out);
    let lines = out.as_chunks_mut::<3>().0;
    let mut named = 0u32;
    for (index, &[line, function, output, input, drive]) in gpio_rows(rom)?.iter().enumerate() {
        if function == GPIO_UNUSED {
            continue;
        }
        // Bit 7 is the state after a reset, which the firmware is not told [O]. Bit 6 has no
        // known meaning and is clear on both boards.
        let line = line & 0x7f;
        let bad = Error::Record(Table::Gpio, index as u8);
        let bytes = lines.get_mut(usize::from(line)).ok_or(bad)?;
        if named & (1 << line) != 0 {
            return Err(bad);
        }
        named |= 1 << line;
        *bytes = [drive >> 4, input & 0x1f, output];
    }
    Ok(())
}

/// Where [`VoltageRail::vfe_equations`] has the reliability limit, the lowest voltage and the
/// over-voltage limit. The request has them in this order, LOGIC first and then SRAM [O].
const LIMITS: [usize; 3] = [0, 4, 2];
/// Output type of an equation, its byte 0x17: a voltage in microvolts (nvgpu
/// `CTRL_PERF_VFE_EQU_OUTPUT_TYPE_VOLT_UV` in `include/nvgpu/pmuif/ctrlperf.h`).
const OUTPUT_TYPE: usize = 0x17;
const OUTPUT_VOLTAGE: u8 = 2;

/// The equations from which the firmware calculates the limits of the two rails. A slot has the
/// number of its equation and, at byte 3, a 2 [O]. All six equations give a voltage on both boards,
/// and the 2 is taken for that output type.
pub fn limits(
    rails: &[VoltageRail; 2],
    vfe: &Vfe<'_>,
    out: &mut [u8; LIMIT_BYTES],
) -> Result<(), Error> {
    idx::zero(out);
    let (mask, slots) = out.split_at_mut(4);
    let mut slots = slots.as_chunks_mut::<LIMIT_SLOT>().0.iter_mut();
    for rail in rails {
        for (limit, slot) in LIMITS.iter().zip(&mut slots) {
            let equation = rail.vfe_equations[*limit];
            if vfe.equation(equation).map(|row| row[OUTPUT_TYPE]) != Some(OUTPUT_VOLTAGE) {
                return Err(Error::Reference(Table::VoltRail, rail.index));
            }
            (slot[0], slot[3]) = (equation, OUTPUT_VOLTAGE);
        }
    }
    set::u32(mask, 0, (1 << (LIMITS.len() * rails.len())) - 1);
    Ok(())
}

/// Bits 1:0 say how the other eight words are to be read.
const REVISION: u32 = 0x2_164c;
/// Bits 27:14 are the intercept in 1/4 mV, 13:0 the slope in 1/1024 mV.
const GPC0: u32 = 0x2_1650;
const GPC0_ID: u8 = 3;
/// `Vin::device_id`, register and intercept step in microvolts of the other sensors: GPC1 to GPC5,
/// the one for LTC, XBAR and SYS, and the SRAM rail's. Their words have the difference to GPC0:
/// slope in bits 10:0 and its sign in 11, intercept in 21:12 and its sign in 22.
const OTHERS: [(u8, u32, i32); 7] = [
    (4, 0x2_1654, 250),
    (5, 0x2_1658, 250),
    (6, 0x2_165c, 250),
    (7, 0x2_1660, 250),
    (8, 0x2_1664, 250),
    (0, 0x2_1668, 250),
    (10, 0x2_166c, 500),
];
const GPC0_INTERCEPT_UV: i32 = 250;
pub const VINS: usize = 1 + OTHERS.len();

/// The fuse words of one card. There is no `Debug` for it: nobody else needs to see them.
#[derive(Clone, Copy)]
pub struct VinFuses {
    revision: u32,
    gpc0: u32,
    others: [u32; OTHERS.len()],
}

/// Why there is no calibration. It never has a fuse word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VinError {
    Read(NvStatus),
    /// This register does not answer, or not twice the same.
    Register(u32),
    /// The VBIOS is for fuses of another revision. nvgpu then uses the VBIOS's one default for all
    /// sensors. No P100 was seen to run on it, so it is refused here.
    Revision,
    /// The VBIOS has another number of sensors than the fuses.
    Count(u8),
    /// This sensor has no fuse word, or its word gives no slope above 0 or a negative intercept.
    Sensor(u8),
}

fn fuse(io: &mut impl RegisterIo, register: u32) -> Result<u32, VinError> {
    let word = io.read32(register).map_err(VinError::Read)?;
    let again = io.read32(register).map_err(VinError::Read)?;
    if word != again || is_pri_fault_word(word) {
        return Err(VinError::Register(register));
    }
    Ok(word)
}

/// A number with its sign in the bit above it.
fn signed(magnitude: u32, negative: u32) -> i32 {
    if negative & 1 != 0 {
        -(magnitude as i32)
    } else {
        magnitude as i32
    }
}

impl VinFuses {
    pub fn read(io: &mut impl RegisterIo) -> Result<Self, VinError> {
        let (revision, gpc0) = (fuse(io, REVISION)?, fuse(io, GPC0)?);
        let mut others = [0; OTHERS.len()];
        for (word, (_, register, _)) in others.iter_mut().zip(OTHERS) {
            *word = fuse(io, register)?;
        }
        Ok(Self {
            revision,
            gpc0,
            others,
        })
    }

    /// Slope and intercept of a sensor in microvolts, rounded down.
    ///
    /// Registers, fields and steps are nvgpu's for GP106 (`gp106_fuse_read_vin_cal_*` in
    /// `common/fuse/fuse_gp106.c`), but for one thing: nvgpu takes only the highest bit of a slope
    /// difference. #332 takes all eleven for GP107, and only that gives the numbers that NVIDIA's
    /// driver sent to two P100s, for all eight sensors of both [O].
    fn sensor(&self, id: u8) -> Option<(i32, i32)> {
        let slope = ((self.gpc0 & 0x3fff) * 1000 / 1024) as i32;
        let intercept = ((self.gpc0 >> 14) & 0x3fff) as i32 * GPC0_INTERCEPT_UV;
        if id == GPC0_ID {
            return Some((slope, intercept));
        }
        let mut others = OTHERS.iter().zip(self.others);
        let (&(_, _, step), word) = others.find(|((other, _, _), _)| *other == id)?;
        Some((
            slope + signed((word & 0x7ff) * 1000 / 1024, word >> 11),
            intercept + signed((word >> 12) & 0x3ff, word >> 22) * step,
        ))
    }

    /// The calibration of the sensors that the VBIOS names, in its order.
    pub fn calibration(
        &self,
        vins: &VinTable,
        out: &mut [VinCalibration; VINS],
    ) -> Result<(), VinError> {
        if u32::from(vins.calibration_revision()) != self.revision & 3 {
            return Err(VinError::Revision);
        }
        if usize::from(vins.count()) != VINS {
            return Err(VinError::Count(vins.count()));
        }
        for (own, vin) in out.iter_mut().zip(vins.vins()) {
            let bad = VinError::Sensor(vin.device_id);
            let (slope, intercept) = self.sensor(vin.device_id).ok_or(bad)?;
            if slope <= 0 || intercept < 0 {
                return Err(bad);
            }
            *own = VinCalibration {
                id: vin.device_id,
                slope: slope as u32,
                intercept: intercept as u32,
            };
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "gp100_board_records_tests.rs"]
pub(super) mod tests;
