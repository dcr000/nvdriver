// SPDX-License-Identifier: MIT
//! The voltages of a P100's operating point, from what the PMU's firmware answered for this card.
//!
//! The request for a point has two voltages for each rail: the one to set, and the lowest one for
//! the clocks that don't follow the voltage, `voltage_min_noise_unaware_uv` in nvgpu's `ctrlvolt.h`
//! (OE4T/linux-nvgpu, `l4t/l4t-r32.7.4`, MIT). The GPC, XBAR, LTC and SYS clocks do follow it. The
//! display clock and HUB2CLK don't.
//!
//! [O] NVIDIA's 580 driver, 268 points recorded on two P100s, each compared with the last answers
//! before it. This holds for both rails of all of them:
//! - The second voltage is the one of the display clock that is asked for with the point.
//! - The first one is the voltage at which the rail's curve reaches the GPC clock, or the second
//!   one if that is higher.
//! - Both are rounded up to 6.25 mV, and are within both upper limits of the rail.
//!
//! Here the second voltage is also never below the rail's lowest one. In the recordings that
//! changes nothing.
//!
//! [O] HUB2CLK is not part of the request, but it needs the voltage too: NVIDIA's driver had it at
//! its P0 maximum only in points with the voltage of the highest display clock. So a point with
//! another display clock must not be used while HUB2CLK is raised.
//!
//! This is arithmetic. It sends nothing, and nothing calls it yet.

use super::start_list::{RailLimits, CURVE_BYTES, RAILS};
use crate::gpu::{
    pmu_clk_vf_status::{self as vf, ClkVfPoint},
    pmu_volt::VOLT_STEP_UV,
};
use core::ops::Range;

/// A display clock of the VBIOS, and the slot of its point for each rail.
#[derive(Clone, Copy, Debug)]
pub struct DisplayPoint {
    pub mhz: u32,
    pub slots: [usize; RAILS],
}

/// Which slot of the curve's window is for what. That follows from the records the firmware got.
#[derive(Clone, Debug)]
pub struct Slots<'a> {
    /// The points of the GPC clock for each rail, lowest voltage first.
    pub gpc: [Range<usize>; RAILS],
    pub display: &'a [DisplayPoint],
}

/// The voltages of a rail in the request for a point, in microvolts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PointVoltage {
    pub target_uv: u32,
    /// Never above `target_uv`.
    pub lowest_uv: u32,
}

/// Why there is no voltage for a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// No display clock of the VBIOS is as high as this one, or it is 0.
    DisplayClock,
    /// The window has no answer in this slot, or one that does not belong there.
    Slot(usize),
    /// The curve of this rail does not reach the GPC clock.
    GpcClock(usize),
    /// The voltage is above an upper limit of this rail.
    Limit(usize),
}

/// The voltages of both rails for a GPC2CLK. That has to be a clock that is sent, the first one of
/// `ClockPlan::point_khz`: the clock in a point is rounded down to a step and is never below P0.
/// `window` and `limits` are the last answers of the firmware. They have to be new for each move:
/// `warm_uv` falls when the card gets warm. `display_khz` is the display clock that the second
/// voltage has to be enough for.
pub fn choose(
    window: &[u8; CURVE_BYTES],
    slots: &Slots<'_>,
    limits: &[RailLimits; RAILS],
    gpc2_khz: u32,
    display_khz: u32,
) -> Result<[PointVoltage; RAILS], Refused> {
    let mhz = display_khz.div_ceil(1000);
    let enough = slots.display.iter().filter(|point| point.mhz >= mhz);
    let display = match enough.min_by_key(|point| point.mhz) {
        Some(display) if mhz != 0 => display,
        _ => return Err(Refused::DisplayClock),
    };
    let mut voltages = [PointVoltage::default(); RAILS];
    for (rail, voltage) in voltages.iter_mut().enumerate() {
        let limits = &limits[rail];
        let slot = display.slots[rail];
        let point = answer(window, slot)?;
        if point.freq_mhz != display.mhz {
            return Err(Refused::Slot(slot));
        }
        let curve_uv = curve(window, slots.gpc[rail].clone(), gpc2_khz.div_ceil(1000))?
            .ok_or(Refused::GpcClock(rail))?;
        let allowed = |uv: u32| {
            uv.checked_next_multiple_of(VOLT_STEP_UV)
                .filter(|uv| *uv <= limits.warm_uv.min(limits.highest_uv))
                .ok_or(Refused::Limit(rail))
        };
        let lowest_uv = allowed(point.volt_uv.max(limits.lowest_uv))?;
        voltage.lowest_uv = lowest_uv;
        voltage.target_uv = allowed(curve_uv)?.max(lowest_uv);
    }
    Ok(voltages)
}

fn answer(window: &[u8; CURVE_BYTES], slot: usize) -> Result<ClkVfPoint, Refused> {
    vf::point(window, slot)
        .filter(|point| point.volt_uv != 0)
        .ok_or(Refused::Slot(slot))
}

/// The voltage of the first point that reaches `mhz`. Along a curve neither value may fall.
fn curve(
    window: &[u8; CURVE_BYTES],
    slots: Range<usize>,
    mhz: u32,
) -> Result<Option<u32>, Refused> {
    let mut found = None;
    let (mut last_mhz, mut last_uv) = (0, 0);
    for slot in slots {
        let point = answer(window, slot)?;
        if point.freq_mhz < last_mhz || point.volt_uv < last_uv {
            return Err(Refused::Slot(slot));
        }
        (last_mhz, last_uv) = (point.freq_mhz, point.volt_uv);
        if point.freq_mhz >= mhz {
            found = found.or(Some(point.volt_uv));
        }
    }
    Ok(found)
}

#[cfg(test)]
#[path = "point_voltage_replay_tests.rs"]
mod replay_tests;
#[cfg(test)]
#[path = "point_voltage_tests.rs"]
mod tests;
