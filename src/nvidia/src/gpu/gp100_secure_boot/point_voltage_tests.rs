// SPDX-License-Identifier: MIT
//! The numbers are made up, not those of a card.
extern crate std;
use super::*;
use crate::{
    gpu::pmu_clk_vf_status::{ENTRY_STRIDE, HEADER_BYTES},
    le::idx,
};
use std::{boxed::Box, vec};

const POINTS: usize = 8;
const LOWEST_UV: [u32; RAILS] = [640_100, 650_000];
const LIMITS: [RailLimits; RAILS] = [
    RailLimits {
        warm_uv: 700_000,
        lowest_uv: LOWEST_UV[0],
        highest_uv: 750_000,
    },
    RailLimits {
        warm_uv: 750_000,
        lowest_uv: LOWEST_UV[1],
        highest_uv: 706_249,
    },
];
/// The third one needs more than the lowest voltage of either rail, the first one less.
const DISPLAY: [DisplayPoint; 3] = [display(400, 16), display(600, 18), display(1000, 20)];
const DISPLAY_UV: [[u32; RAILS]; 3] = [[600_000; 2], LOWEST_UV, [644_000, 657_000]];
const SLOTS: Slots<'_> = Slots {
    gpc: [0..POINTS, POINTS..2 * POINTS],
    display: &DISPLAY,
};

const fn display(mhz: u32, slot: usize) -> DisplayPoint {
    DisplayPoint {
        mhz,
        slots: [slot, slot + 1],
    }
}

/// The curves: 1000 to 1700 MHz, at 630 to 700 mV on LOGIC and 10 mV more on SRAM.
fn gpc_point(rail: usize, index: usize) -> (u32, u32) {
    let index = index as u32;
    let uv = 630_000 + 10_000 * (index + rail as u32);
    (1000 + 100 * index, uv)
}

struct Window(Box<[u8; CURVE_BYTES]>);

impl Window {
    fn new() -> Self {
        let bytes = vec![0; CURVE_BYTES].into_boxed_slice();
        let mut window = Self(bytes.try_into().unwrap());
        window.0[0] = 5;
        window.0[2] = 5;
        window.0[4] = 22;
        for rail in 0..RAILS {
            for index in 0..POINTS {
                window.set(SLOTS.gpc[rail].start + index, gpc_point(rail, index));
            }
            for (point, uv) in DISPLAY.iter().zip(DISPLAY_UV) {
                window.set(point.slots[rail], (point.mhz, uv[rail]));
            }
        }
        window
    }

    fn set(&mut self, slot: usize, (mhz, uv): (u32, u32)) {
        self.0[8 + slot / 8] |= 1 << (slot % 8);
        let entry = HEADER_BYTES + slot * ENTRY_STRIDE;
        idx::put_u32(&mut *self.0, entry + 0x0c, mhz);
        idx::put_u32(&mut *self.0, entry + 0x10, uv);
    }

    fn choose(&self, gpc2_khz: u32, display_khz: u32) -> Result<[PointVoltage; RAILS], Refused> {
        choose(&self.0, &SLOTS, &LIMITS, gpc2_khz, display_khz)
    }
}

#[test]
fn a_point_has_the_higher_one_of_two_voltages() {
    let window = Window::new();
    // The voltage to set and the lowest one, for LOGIC and for SRAM.
    for (gpc2_khz, display_khz, logic, sram) in [
        // The rail's lowest voltage, also for a display clock that needs less.
        (1_000_000, 600_000, [643_750, 643_750], [650_000, 650_000]),
        (1_000_000, 400_000, [643_750, 643_750], [650_000, 650_000]),
        // A higher display clock.
        (1_000_000, 1_000_000, [650_000, 650_000], [662_500, 662_500]),
        // The curve gives the same, then more.
        (1_200_000, 1_000_000, [650_000, 650_000], [662_500, 662_500]),
        (1_300_000, 1_000_000, [662_500, 650_000], [675_000, 662_500]),
        (1_600_000, 600_000, [693_750, 643_750], [700_000, 650_000]),
        // Between two points the next one counts.
        (1_200_001, 1_000_000, [662_500, 650_000], [675_000, 662_500]),
        (1_000_000, 600_001, [650_000, 650_000], [662_500, 662_500]),
        (1_000_000, 1, [643_750, 643_750], [650_000, 650_000]),
    ] {
        let expected = [logic, sram].map(|[target_uv, lowest_uv]| PointVoltage {
            target_uv,
            lowest_uv,
        });
        let voltages = window.choose(gpc2_khz, display_khz);
        assert_eq!(voltages, Ok(expected), "{gpc2_khz} {display_khz}");
    }
}

#[test]
fn no_voltage_is_below_what_a_clock_needs() {
    let window = Window::new();
    for gpc2_khz in (900_000..=1_600_000).step_by(12_500) {
        for (point, needed) in DISPLAY.iter().zip(DISPLAY_UV) {
            let voltages = window.choose(gpc2_khz, point.mhz * 1000).unwrap();
            for (rail, voltage) in voltages.into_iter().enumerate() {
                let mut points = (0..POINTS).map(|index| gpc_point(rail, index));
                let curve = points.find(|(mhz, _)| mhz * 1000 >= gpc2_khz).unwrap();
                assert!(voltage.target_uv >= curve.1.max(voltage.lowest_uv));
                assert!(voltage.lowest_uv >= needed[rail].max(LOWEST_UV[rail]));
                // And less than a step above it.
                let most = curve.1.max(needed[rail]).max(LOWEST_UV[rail]);
                assert!(voltage.target_uv < most + VOLT_STEP_UV);
                assert_eq!(voltage.target_uv % VOLT_STEP_UV, 0);
                assert_eq!(voltage.lowest_uv % VOLT_STEP_UV, 0);
            }
        }
    }
}

#[test]
fn clocks_without_a_point_and_voltages_above_a_limit_are_refused() {
    let window = Window::new();
    for display_khz in [0, 1_000_001, u32::MAX] {
        let refused = window.choose(1_000_000, display_khz);
        assert_eq!(refused, Err(Refused::DisplayClock));
    }
    for gpc2_khz in [1_700_001, u32::MAX] {
        let refused = window.choose(gpc2_khz, 600_000);
        assert_eq!(refused, Err(Refused::GpcClock(0)));
    }
    // 710 mV on SRAM, and its limit would allow 706.249.
    let refused = window.choose(1_700_000, 600_000);
    assert_eq!(refused, Err(Refused::Limit(1)));

    // Each of the two upper limits counts, for each of the two voltages.
    let choose = |limits| choose(&window.0, &SLOTS, &limits, 1_600_000, 1_000_000);
    assert!(choose(LIMITS).is_ok());
    for rail in 0..RAILS {
        for uv in [0, 649_999, 693_749] {
            let (mut warm, mut highest) = (LIMITS, LIMITS);
            warm[rail].warm_uv = uv;
            highest[rail].highest_uv = uv;
            assert_eq!(choose(warm), Err(Refused::Limit(rail)));
            assert_eq!(choose(highest), Err(Refused::Limit(rail)));
        }
        let mut limits = LIMITS;
        limits[rail].lowest_uv = u32::MAX;
        assert_eq!(choose(limits), Err(Refused::Limit(rail)));
    }
}

#[test]
fn a_window_without_the_right_answers_is_refused() {
    let choose = |window: &Window| window.choose(1_000_000, 600_000);
    // The header of another group or class, or fewer points.
    for (at, value, slot) in [(0, 4, 18), (2, 4, 18), (4, 18, 18), (5, 3, 18), (4, 19, 19)] {
        let mut window = Window::new();
        window.0[at] = value;
        assert_eq!(choose(&window), Err(Refused::Slot(slot)), "{at}");
    }
    // Any point that is needed: not in use, without an answer, or with another clock.
    for slot in (0..2 * POINTS).chain(DISPLAY[1].slots) {
        let mut window = Window::new();
        window.0[8 + slot / 8] &= !(1 << (slot % 8));
        assert_eq!(choose(&window), Err(Refused::Slot(slot)));
        let mut window = Window::new();
        window.set(slot, (0, 0));
        assert_eq!(choose(&window), Err(Refused::Slot(slot)));
        let mut window = Window::new();
        window.set(slot, (601, 0));
        assert_eq!(choose(&window), Err(Refused::Slot(slot)));
    }
    for slot in DISPLAY[1].slots {
        let mut window = Window::new();
        window.set(slot, (601, 650_000));
        assert_eq!(choose(&window), Err(Refused::Slot(slot)));
    }
    // A curve on which the clock or the voltage falls.
    for (mhz, uv) in [(1_099, 720_000), (2_000, 639_999)] {
        let mut window = Window::new();
        window.set(2, (mhz, uv));
        assert_eq!(choose(&window), Err(Refused::Slot(2)));
    }
}
