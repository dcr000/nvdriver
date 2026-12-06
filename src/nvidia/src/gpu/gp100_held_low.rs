//! GP100 (Tesla P100): a limit move up that is taken as arrived although its GPC clock stays
//! just under the rung asked for ("held low", report 52).
//!
//! What was seen: card 0a, hot (73 to 76 C) and loaded under a 150 W cap, holds 762.5 mV at
//! both rung 0x2d (1252 MHz, GPC2 2505000 kHz) and rung 0x2e (1265 MHz, 2531000 kHz). Asked to
//! step up from 0x2d to 0x2e, the PMU answered 0 to the voltage request (the voltage it
//! already had) and to the clock request, and for the whole 8 s watch the counter read a
//! steady 2505907..2505953 kHz: rung 0x2d's clock, 0.04 % above it. The same card, holding
//! 0x2e, slipped to that clock by itself 2 min earlier (`SAMPLE_LOW`). Nothing on our side was
//! wrong; the firmware holds the next lower point at that voltage when the card is hot.
//!
//! The rule (`held_low`), for a limit move up only (`Low::begin`): when the rung moved to has
//! the same rails as the rung it comes from (both regulators, target and floor), every request
//! and every sample answered 0, the watch ran its full time, and every sample was steady (all
//! within 0.2 % of each other) between the origin rung's clock less 0.2 % and the target's
//! clock less 0.2 %, the move counts as arrived and held low: the card stays on the rung moved
//! to, with no way back and no lowered ceiling. The caller also requires both rails to read
//! back their targets (`Rtos::point_rails`) and the guard not to have tripped. That is the
//! state the card reaches by itself under `SAMPLE_LOW`; the regulators are at the voltage both
//! rungs share, so nothing is set that the card did not already hold. The next move up goes
//! to the next rung, whose rails are higher, as a normal move.
//!
//! A held-low move does not start the failed-moves-up count again (`UpFailures::arrived_up`
//! is for a clock that arrived), so `MAX_UP_FAILURES` stays a hard stop.

use super::gp100_operating_point::{Point, RAILS};

/// Samples a watch needs before it may end held low: 8 s at 100 ms is about 75, and the
/// counter updates about once a second, so 40 samples span at least four counter windows.
pub const MIN_SAMPLES: u32 = 40;

/// The tolerance of a rung's clock (`gp100_ladder::within`, `sample_low`): 0.2 %.
pub const fn tolerance(clock: u32) -> u32 {
    clock / 500
}

/// What one sample of the watch saw, for `held_low`: all samples (`gp100_move_watch::Watch`
/// only keeps those within 1 % of the target).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    pub samples: u32,
    /// Samples that read 0 (no counter value).
    pub zeros: u32,
    /// Lowest and highest non-zero sample (u32::MAX / 0: none).
    pub min: u32,
    pub max: u32,
    /// A sample request did not answer 0 (`Rtos::move_sample`).
    pub refused: bool,
}

impl Span {
    pub const NEW: Self = Self {
        samples: 0,
        zeros: 0,
        min: u32::MAX,
        max: 0,
        refused: false,
    };

    pub fn feed(&mut self, khz: u32) {
        self.samples = self.samples.saturating_add(1);
        if khz == 0 {
            self.zeros = self.zeros.saturating_add(1);
        } else {
            self.min = self.min.min(khz);
            self.max = self.max.max(khz);
        }
    }
}

/// One move's held-low candidate (`Rtos::pending`): whether the rule may apply at all, and
/// what it is judged against. At most 64 bytes, so the kernel moves it without a `memcpy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Low {
    /// A limit move up between two rungs with the same rails.
    pub eligible: bool,
    /// The origin rung's GPC clock (kHz, doubled).
    pub origin_clock: u32,
    /// The origin rung's rail targets (µV): what the regulators should read when a move's
    /// voltage request was not sent (`Rtos::missed_move`).
    pub origin_rails: [u32; RAILS],
    pub span: Span,
}

impl Low {
    pub const NONE: Self = Self {
        eligible: false,
        origin_clock: 0,
        origin_rails: [0; RAILS],
        span: Span::NEW,
    };

    /// A move from `origin` to `target`: `limit` true for a move of the application clock
    /// limit (`MoveCheck::Limit`), `up` true when the rung rises.
    pub fn begin(limit: bool, up: bool, origin: &Point, target: &Point) -> Self {
        Self {
            eligible: limit && up && same_rails(origin, target),
            origin_clock: origin.clocks[0],
            origin_rails: [origin.rails[0].target_uv, origin.rails[1].target_uv],
            span: Span::NEW,
        }
    }

    /// The watch ended not arrived after its full time: `held_low` for this move.
    pub fn holds(&self, target_clock: u32) -> bool {
        self.eligible && held_low(self.origin_clock, target_clock, &self.span)
    }
}

/// Both regulators' target and floor are the same at `a` and `b`.
pub fn same_rails(a: &Point, b: &Point) -> bool {
    a.rails == b.rails
}

/// The held-low rule on the samples of a watch that ended not arrived (see the module
/// documentation). `origin` and `target` are the two rungs' GPC clocks (kHz, doubled).
pub fn held_low(origin: u32, target: u32, span: &Span) -> bool {
    if target <= origin || span.refused || span.zeros != 0 || span.samples < MIN_SAMPLES {
        return false;
    }
    if span.max < span.min {
        return false;
    }
    let low = origin.saturating_sub(tolerance(origin));
    let high = target.saturating_sub(tolerance(target));
    let steady = span.max - span.min <= tolerance(origin);
    steady && span.min >= low && span.max < high
}

#[cfg(test)]
#[path = "gp100_held_low_tests.rs"]
mod tests;
