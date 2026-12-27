//! The voltage and temperature records of a Tesla P100 (GP100), from the card's own VBIOS.
//!
//! NVIDIA's signed PMU firmware (580.178.04) can only set a voltage after the driver has described
//! the board to it: the regulators, the rails, the policy that ties the rails together, and the
//! temperature channels that the voltage equations read. Each subject is one group of records in
//! the firmware's memory (a "board object group"), and one request makes the firmware read it.
//!
//! This builds the bytes of those five groups. It sends nothing and reads and writes no register.
//! The voltages in them are the limits of the VBIOS, unchanged. A table of another shape gives an
//! error and no bytes.
//!
//! The P100 has two rails. LOGIC has a regulator that is set with a code on seven GPIO lines, SRAM
//! has one that is set with a PWM. GP107 and GV100 have one PWM rail.
//!
//! Where the layout comes from:
//! - Regions, group headers, the PWM regulator, the first part of a rail and the temperature
//!   channel are those of `pmu_volt`. GP107 has the same ones in #332, which has tests that compare
//!   them with NVIDIA's records. The last part of a rail, the ranges of the temperature channels
//!   and byte 1 of the two temperature headers are from there too.
//! - The fields of a GPIO regulator and of a policy for two rails, in this order, are in nvgpu's
//!   `gpmuifvolt.h`. The numbers of the two rails are in its `ctrlvolt.h`. nvgpu is here
//!   OE4T/linux-nvgpu, branch `l4t/l4t-r32.7.4`. All its files that this module names have the MIT
//!   license.
//! - [O] NVIDIA's 580 driver sends these five groups to a P100 with these sizes, at these offsets
//!   and in this order (`gp100_replay` in #2277). The ignored test
//!   `gp100_volt_records_match_recording` compares them. On two P100s the regulators, the rails,
//!   the policy and the temperature channels are equal.
//! - [O] The type of a GPIO regulator: NVIDIA's driver writes 1 in all eight recorded starts of two
//!   P100s. We found no public header that names the value: nvgpu has the field
//!   (`nv_pmu_boardobj.type` in `gpmuifboardobj.h`) and a number for the PWM type only.
//!
//! **Known to differ** (stock divergence SD-290): eleven bytes in the row of the temperature
//! sensor. [O] NVIDIA's driver writes them, not 0 and the same in all eight starts. They are 0
//! here, because nothing public says what they mean. In nvgpu's `gpmuifthermsensor.h` the record of
//! a GPU sensor ends after its type and its index; further fields belong to other types of sensor
//! only.
//! #332 says that NVIDIA's driver leaves this part of the row uninitialised on GP107. That can be
//! so here too, because a leftover can repeat, but it is not shown. Nothing may be sent to a card
//! before this is settled.

use super::{
    gp100_clock_tables::FIXED,
    gp100_perf_tables::{THERM_CHANNEL_DEVICE, THERM_DEVICE_GPU},
    gp100_vbios_tables::{records, Error, Gp100Rom, Gp100Tables, Table},
    gp100_voltage::{VoltageDevice, DEVICE_PSV, DEVICE_TYPE_1, DOMAIN_LOGIC, DOMAIN_SRAM},
    pmu_volt::{
        self as volt, vfe_index, ThermChannelDeviceRow, VoltDeviceRow, VoltRailEquations,
        VoltRailRow,
    },
};
use crate::le;

/// The type of a GPIO regulator. [O] As in NVIDIA's record of two P100s, see the module's text.
const DEVICE_TYPE_GPIO_VID: u8 = 1;
/// A GPIO line that is not there. [O] As in NVIDIA's record.
const NO_LINE: u8 = 0xff;
/// The PWM of the SRAM rail, channel 1 of the voltage PWMs (`VoltageDevice::pwm_registers`).
/// `fan_cooler` has the number. [O] As in NVIDIA's record.
const PWM_SOURCE_THERM_VID_1: u32 = volt::PWM_SOURCE_THERM_VID_0 + 1;
/// Byte 1 of a temperature group. The other groups have 0xff there. As on GP107.
const THERM_HEADER_BYTE_1: u8 = 1;
/// Where BIT `P` has the pointer of the power equation table (`pwr_equation` of GV100).
const POWER_EQUATIONS_POINTER: usize = 0x40;
/// The version of that table in the VBIOS of two P100s. No other one was seen.
const POWER_EQUATIONS_VERSION: u8 = 0x10;
/// Where a VFE equation says what it gives (nvgpu `output_type`), and the two kinds used here. [O]
/// In the VBIOS of two P100s all equations of the rails give a voltage and both of the policy a
/// difference of voltages.
const EQUATION_OUTPUT: usize = 0x17;
const OUTPUT_VOLTAGE: u8 = 2;
const OUTPUT_VOLTAGE_DELTA: u8 = 4;

/// Why the tables give no records.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The regulator of this VBIOS voltage domain has another type, or voltages that do not fit.
    Regulator(u8),
    /// The regulator and the GPIO table do not name the same VID lines.
    VidLines,
    /// The table of power equations cannot be read, or this rail names a row that is not in it.
    PowerEquations(Error),
    /// The policy lacks one of its two equations.
    Policy,
    /// This VFE equation gives something else than the rail or the policy that names it needs.
    EquationOutput(u8),
    /// This row of the temperature device table is not the plain GPU sensor, or there is not just
    /// one.
    ThermDevice(u8),
    /// This row of the temperature channel table has a provider, type or flags that are not known.
    ThermChannel(u8),
    /// The buffer has not the size of the group.
    Size,
}

/// The groups, in the order in which NVIDIA's driver sends them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Group {
    VoltDevices,
    VoltRails,
    VoltPolicies,
    ThermDevices,
    ThermChannels,
}

/// Where a group belongs: PMU unit and class of its request, offset and size in the memory that the
/// driver shares with the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    pub unit: u8,
    pub class: u8,
    pub offset: u32,
    pub size: u32,
}

impl Group {
    pub const ALL: [Self; 5] = [
        Self::VoltDevices,
        Self::VoltRails,
        Self::VoltPolicies,
        Self::ThermDevices,
        Self::ThermChannels,
    ];

    pub const fn region(self) -> Region {
        let (unit, class, offset, size) = match self {
            Self::VoltDevices => (
                volt::UNIT_VOLT,
                volt::CLASS_VOLT_DEVICE,
                volt::SS_OFF_VOLT_DEVICE_SET,
                volt::SS_SIZE_VOLT_DEVICE_SET,
            ),
            Self::VoltRails => (
                volt::UNIT_VOLT,
                volt::CLASS_VOLT_RAIL,
                volt::SS_OFF_VOLT_RAIL_SET,
                volt::SS_SIZE_VOLT_RAIL_SET,
            ),
            Self::VoltPolicies => (
                volt::UNIT_VOLT,
                volt::CLASS_VOLT_POLICY,
                volt::SS_OFF_VOLT_POLICY_SET,
                volt::SS_SIZE_VOLT_POLICY_SET,
            ),
            Self::ThermDevices => (
                volt::UNIT_THERM,
                volt::CLASS_THERM_DEVICE,
                volt::SS_OFF_THERM_DEVICE_SET,
                volt::SS_SIZE_THERM_DEVICE_SET,
            ),
            Self::ThermChannels => (
                volt::UNIT_THERM,
                volt::CLASS_THERM_CHANNEL,
                volt::SS_OFF_THERM_CHANNEL_SET,
                volt::SS_SIZE_THERM_CHANNEL_SET,
            ),
        };
        Region {
            unit,
            class,
            offset,
            size,
        }
    }
}

/// The checked tables of one card. All checks are in `from_tables`, so there are records for all
/// five groups or for none.
pub struct VoltRecords<'t, 'rom> {
    tables: &'t Gp100Tables<'rom>,
    logic: &'t VoltageDevice,
    sram: &'t VoltageDevice,
    /// The PWM of the SRAM regulator: counts of a period, and the voltage of one count.
    pwm_period: u32,
    pwm_step_uv: u32,
}

impl<'t, 'rom> VoltRecords<'t, 'rom> {
    /// `tables` are those of `rom`.
    pub fn from_tables(
        rom: &Gp100Rom<'rom>,
        tables: &'t Gp100Tables<'rom>,
    ) -> Result<Self, Refused> {
        let voltage = &tables.voltage;
        let regulator = |domain, kind| {
            voltage
                .device_for_domain(domain)
                .filter(|device| device.kind == kind)
                .ok_or(Refused::Regulator(domain))
        };

        // The regulator and the GPIO table name the same lines, without a gap.
        let logic = regulator(DOMAIN_LOGIC, DEVICE_TYPE_1)?;
        let mask = tables.gpio.vid_mask;
        let lines = mask.trailing_ones();
        if logic.vid_mask() != Some(mask) || lines == 0 || lines != mask.count_ones() {
            return Err(Refused::VidLines);
        }
        // Code 0 gives the highest voltage, and each code after it a step less. The last codes may
        // be below the minimum: the firmware gets the minimum as well.
        if logic.scale_uv >= 0
            || logic.base_uv < logic.min_uv
            || logic.base_uv > logic.max_uv
            || logic.max_uv > volt::PWM_RAIL_MAX_UV
            || logic.gpio_vid_uv(mask).is_none_or(|lowest| lowest <= 0)
        {
            return Err(Refused::Regulator(DOMAIN_LOGIC));
        }

        // The parser has checked that the full scale stays within the device's maximum.
        let sram = regulator(DOMAIN_SRAM, DEVICE_PSV)?;
        if sram.max_uv > volt::PWM_RAIL_MAX_UV {
            return Err(Refused::Regulator(DOMAIN_SRAM));
        }
        let (pwm_period, pwm_step_uv) = sram
            .pwm_period()
            .zip(u32::try_from(sram.scale_uv).ok())
            .filter(|&(period, scale)| scale != 0 && scale.is_multiple_of(period))
            .map(|(period, scale)| (period, scale / period))
            .ok_or(Refused::Regulator(DOMAIN_SRAM))?;

        // `Gp100Tables` has checked the VFE equations of the rails and of the policy.
        check_power_equations(rom, tables).map_err(Refused::PowerEquations)?;
        if voltage.policy_vfe_equations().count() != 2 {
            return Err(Refused::Policy);
        }
        let gives = |index: u8, output: u8| match tables.vfe.equation(index) {
            Some(equation) if equation[EQUATION_OUTPUT] == output => Ok(()),
            _ => Err(Refused::EquationOutput(index)),
        };
        for index in voltage.rail_vfe_equations() {
            gives(index, OUTPUT_VOLTAGE)?;
        }
        for index in voltage.policy_vfe_equations() {
            gives(index, OUTPUT_VOLTAGE_DELTA)?;
        }

        // One GPU sensor, without the two bytes whose place in the record is not known.
        let mut sensors = 0;
        for (index, device) in tables.thermal.devices().iter().enumerate() {
            let &[THERM_DEVICE_GPU, extra @ ..] = device else {
                continue;
            };
            sensors += 1;
            if sensors > 1 || !le::idx::eq(&extra, &[0, 0]) {
                return Err(Refused::ThermDevice(index as u8));
            }
        }
        // What #332 accepts for GP107. It does not look at bits 6 and 7 of the flags either.
        for (index, channel) in tables.thermal.channels().iter().enumerate() {
            let &[THERM_CHANNEL_DEVICE, _, provider, channel_type, flags] = channel else {
                continue;
            };
            if provider > 3 || channel_type != provider || flags & 0x3f != 1 {
                return Err(Refused::ThermChannel(index as u8));
            }
        }

        Ok(Self {
            tables,
            logic,
            sram,
            pwm_period,
            pwm_step_uv,
        })
    }

    /// Writes a group. `out` has exactly the size of its region.
    pub fn write(&self, group: Group, out: &mut [u8]) -> Result<(), Refused> {
        if out.len() != group.region().size as usize {
            return Err(Refused::Size);
        }
        le::idx::zero(out);
        match group {
            Group::VoltDevices => self.write_volt_devices(out),
            Group::VoltRails => self.write_volt_rails(out),
            Group::VoltPolicies => self.write_volt_policies(out),
            Group::ThermDevices => self.write_therm_devices(out),
            Group::ThermChannels => self.write_therm_channels(out),
        }
    }

    fn write_volt_devices(&self, out: &mut [u8]) -> Result<(), Refused> {
        let (header, rows) = split(out)?;
        let (logic, sram) = (self.logic, self.sram);
        volt::write_volt_device_grp_hdr(header, (1 << logic.index) | (1 << sram.index));

        // nvgpu `nv_pmu_volt_volt_device_vid_boardobj_set`: base, scale, the lines and the mask of
        // the lines that are there.
        // Bits 8 to 23 of the LOGIC row's first parameter have a value in the VBIOS that is not
        // understood. [O] NVIDIA's record is the same without them.
        let row = slot(rows, logic.index)?;
        device_row(logic, logic.scale_uv.unsigned_abs()).write(row, DEVICE_TYPE_GPIO_VID);
        le::set::u32(row, 0x1c, logic.base_uv);
        le::set::u32(row, 0x20, logic.scale_uv as u32);
        for (line, vid) in row[0x24..0x2c].iter_mut().zip(&self.tables.gpio.vids) {
            *line = vid.map_or(NO_LINE, |vid| vid.line);
        }
        row[0x2c] = self.tables.gpio.vid_mask;

        device_row(sram, self.pwm_step_uv).write_pwm(
            slot(rows, sram.index)?,
            PWM_SOURCE_THERM_VID_1,
            self.pwm_period,
            sram.base_uv as i32,
            sram.scale_uv,
        );
        Ok(())
    }

    fn write_volt_rails(&self, out: &mut [u8]) -> Result<(), Refused> {
        let (header, rows) = split(out)?;
        let voltage = &self.tables.voltage;
        volt::write_volt_rail_grp_hdr(header, 0b11, voltage.domain_hal);

        // As on GP107: every clock that is not fixed. [O] The same for both rails.
        let clock_domains = mask(self.tables.clocks.domains.domains(), |d| d.usage != FIXED);
        for (rail, device) in voltage.rails().iter().zip([self.logic, self.sram]) {
            // The firmware does not get the boot voltage and its equation (GP107).
            let [reliability, alt_reliability, over_voltage, _boot, minimum, margin] =
                rail.vfe_equations.map(vfe_index);
            let row = slot(rows, rail.index)?;
            VoltRailRow {
                equations: VoltRailEquations {
                    reliability,
                    alt_reliability,
                    over_voltage,
                    minimum,
                    margin,
                    leakage: rail.power_equation,
                    // The row of the VBIOS ends before it. [O] 0xff in NVIDIA's record too.
                    dynamic: u8::MAX,
                },
                device: device.index,
                device_mask: 1 << device.index,
                clock_domains,
            }
            .write(row);
            // The rail: 1 is LOGIC, 2 is SRAM (nvgpu `CTRL_VOLT_DOMAIN_*`).
            row[0x3d] = device.volt_domain + 1;
            le::set::u32(row, 0x46, u32::MAX);
        }
        Ok(())
    }

    fn write_volt_policies(&self, out: &mut [u8]) -> Result<(), Refused> {
        let (header, rows) = split(out)?;
        let voltage = &self.tables.voltage;
        volt::write_volt_policy_grp_hdr(header, 1, voltage.perf_core_policy);

        // A policy for one rail has the type of its VBIOS row, and its rail at +6 (GP107, GV100).
        // For two rails nvgpu's `nv_pmu_volt_volt_policy_srms_boardobj_set` has the second rail,
        // the two equations, two offsets that stay 0, and the time between the steps of the two
        // rails. [O] The equations have 16 bits here, 8 in nvgpu.
        let policy = &voltage.policy;
        let row: &mut [u8; volt::VOLT_POLICY_ENTRY_BYTES] = slot(rows, 0)?;
        row[0x00] = policy.kind;
        row[0x06] = policy.master_domain;
        row[0x07] = policy.slave_domain;
        le::set::u16(row, 0x08, vfe_index(policy.delta_min_equation));
        le::set::u16(row, 0x0a, vfe_index(policy.delta_max_equation));
        le::set::u16(row, 0x14, policy.settle_time_intermediate_us);
        Ok(())
    }

    /// Eleven bytes of the sensor's row stay 0, stock divergence SD-290. See the module's text.
    fn write_therm_devices(&self, out: &mut [u8]) -> Result<(), Refused> {
        let (header, rows) = split(out)?;
        let devices = self.tables.thermal.devices();
        volt::write_therm_device_grp_hdr(header, mask(devices, |d| d[0] == THERM_DEVICE_GPU));
        header[1] = THERM_HEADER_BYTE_1;

        for (row, device) in rows.iter_mut().zip(devices) {
            if device[0] == THERM_DEVICE_GPU {
                volt::write_therm_device_gpu_entry(row);
            }
        }
        Ok(())
    }

    fn write_therm_channels(&self, out: &mut [u8]) -> Result<(), Refused> {
        let (header, rows) = split(out)?;
        let channels = self.tables.thermal.channels();
        volt::write_therm_channel_grp_hdr(header, mask(channels, |c| c[0] == THERM_CHANNEL_DEVICE));
        header[1] = THERM_HEADER_BYTE_1;

        for (row, channel) in rows.iter_mut().zip(channels) {
            let &[THERM_CHANNEL_DEVICE, device, provider, channel_type, _] = channel else {
                continue;
            };
            // The range of the sensor in 1/256 °C: provider 0 is the GPU temperature.
            let (min_temp, max_temp) = if provider == 0 {
                (-40 << 8, 135 << 8)
            } else {
                (-256 << 8, (256 << 8) - 8)
            };
            ThermChannelDeviceRow {
                scaling_enabled: true,
                scaling: 1 << 8,
                offset_sw: 0,
                range_valid: true,
                min_temp,
                max_temp,
                channel_type,
                device,
                provider,
            }
            .write(row);
        }
        Ok(())
    }
}

/// Whether each rail names a row of the power equation table that is in use (type not 0). Only that
/// is read. The sizes are those GV100's reader accepts, which does not look at the version.
fn check_power_equations(rom: &Gp100Rom<'_>, tables: &Gp100Tables<'_>) -> Result<(), Error> {
    const TABLE: Table = Table::PowerEquations;
    let data = rom.perf_table(TABLE, POWER_EQUATIONS_POINTER)?;
    let &[POWER_EQUATIONS_VERSION, header, stride, count @ 1..=32, ..] = data else {
        return Err(Error::Header(TABLE));
    };
    if header < 4 || stride < 25 {
        return Err(Error::Header(TABLE));
    }
    let (header, stride, count) = (header.into(), usize::from(stride), count.into());
    let rows = records(TABLE, data, header, stride, count)?;
    for rail in tables.voltage.rails() {
        let kind = rows.get(usize::from(rail.power_equation) * stride);
        if kind.is_none_or(|&kind| kind == 0) {
            return Err(Error::Reference(TABLE, rail.index));
        }
    }
    Ok(())
}

/// The part that both kinds of regulator have.
fn device_row(device: &VoltageDevice, step_uv: u32) -> VoltDeviceRow {
    VoltDeviceRow {
        switch_delay_us: device.settle_time_us.into(),
        min_uv: device.min_uv,
        max_uv: device.max_uv,
        step_uv,
    }
}

/// Bit n is set when row n is wanted. The parsers accept at most 32 rows.
fn mask<T>(rows: &[T], wanted: impl Fn(&T) -> bool) -> u32 {
    let bits = rows.iter().zip(0..32).filter(|(row, _)| wanted(row));
    bits.fold(0, |mask, (_, bit)| mask | (1 << bit))
}

/// The header of a group and its rows.
fn split<const HEADER: usize, const ROW: usize>(
    out: &mut [u8],
) -> Result<(&mut [u8; HEADER], &mut [[u8; ROW]]), Refused> {
    let (header, rows) = out.split_first_chunk_mut().ok_or(Refused::Size)?;
    Ok((header, rows.as_chunks_mut().0))
}

fn slot<const ROW: usize>(rows: &mut [[u8; ROW]], index: u8) -> Result<&mut [u8; ROW], Refused> {
    rows.get_mut(usize::from(index)).ok_or(Refused::Size)
}

#[cfg(test)]
#[path = "gp100_volt_records_tests.rs"]
pub(super) mod tests;
