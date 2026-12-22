//! GP100 (Tesla P100): a plan move's arrival watch spread over the hold's park loop wakes.
//!
//! A move sends its requests (sanity check, voltage, clock up; sanity check, clock down) under
//! the node lock, then watches the GPC counter until it shows the rung's clock
//! (`gp100_ladder::Arrival`: 1.3 s within 0.2 % above the open-loop limit), then reads the
//! rails back (down: after its voltage request). The watch is 99 % of a move's time and needs
//! the node lock only for each sample (one PMU request through the PRAMIN window). `Watch`
//! keeps the watch between the wakes: the hold's tick and its 100 ms polls take one sample
//! each, under the node lock, and leave it free between them.
//!
//! What stays as it was: the same sample every `ARRIVAL_GAP_MS`, the same `Arrival` rule, the
//! same `ARRIVAL_MS` of watching before a move counts as not arrived, and every outcome and
//! the way back of a limit move (`after_leg`, as `Rtos::follow_limit` did in one piece). A
//! sample with no reading (0) starts the stable stretch again, as one off target does. Two
//! more things are new, both so that a node lock held by an ioctl cannot make a move look
//! better or worse than it is:
//! - a gap between two samples longer than `GAP_MAX_MS` (the poll could not take the lock)
//!   starts the stable stretch again: every counter update (about 1020 ms apart) inside the
//!   stretch is still seen;
//! - the `ARRIVAL_MS` deadline counts watched time only (a long gap counts as one normal
//!   pass), so a busy lock does not turn into a failed move and a lowered ceiling; a watch
//!   ends after `WATCH_LIMIT_MS` whatever happens.
//!
//! A lock busy for many seconds at a time (a CUDA context made and freed about once a second:
//! card 09 got 4 samples in 34 s, the longest gap 18 s) still keeps `Arrival`'s 1.3 s stretch
//! from ever completing, because every long gap starts it again. So a watch that had such gaps
//! is judged at its end by what it saw (`Watch::starved_on_target`): the last run of samples
//! within 0.2 % spanning at least `ARRIVAL_STABLE_MS`, with nothing off target or 0 after its
//! first sample, is an arrival, flagged (`Watch::gapped`, note `RUNG_GAPS`).

use super::gp100_app_clock::{after_limit_move, rung_after_failed_back, AfterLimitMove};
use super::gp100_ladder::{
    hold_after_fallback, within, Arrival, Outcome, ARRIVAL_GAP_MS, ARRIVAL_MS, ARRIVAL_STABLE_MS,
};

/// The longest gap between two samples that keeps the stable stretch (ms): half a counter
/// update (about 1020 ms apart), five normal passes.
pub const GAP_MAX_MS: u32 = 500;
/// The longest a watch may last in all (ms), however many samples the lock let through.
pub const WATCH_LIMIT_MS: u32 = 4 * ARRIVAL_MS;

/// What one sample did to the watch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Not yet: sample again `ARRIVAL_GAP_MS` later.
    Wait,
    Arrived,
    /// `ARRIVAL_MS` of watching passed (or `WATCH_LIMIT_MS` in all).
    NotArrived,
}

/// One move's arrival watch (`Rtos::rung_arrival` before, now across wakes). At most 64 bytes,
/// so that the kernel moves it without a `memcpy` call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Watch {
    /// The rung's GPC clock (kHz, doubled).
    clock: u32,
    started_ms: u64,
    /// The last sample's time, ms after the start (0 while `samples` is 0).
    last_ms: u32,
    /// Watched time (ms): gaps up to `GAP_MAX_MS` as they were, longer ones as one pass.
    counted_ms: u32,
    arrival: Arrival,
    /// The first sample of the current run of samples within 0.2 % of the clock (any sample
    /// outside it, or a 0, ends the run; long gaps do not), ms after the start (`NO_RUN`:
    /// none): the evidence `feed` judges a starved watch by at its end.
    run_since: u32,
    samples: u16,
    /// The watch arrived by that evidence (`gapped`), not by `Arrival`.
    gapped: bool,
    khz: u32,
    /// The lowest and highest sample within 1 % of the clock (0 / 0: none).
    low: u32,
    high: u32,
    /// Ms from the start to the arrival (`u32::MAX`: none).
    at: u32,
    /// For `RUNG_WATCH`: non-zero samples outside 0.2 % of the clock (`gp100_ladder::within`),
    /// the lowest non-zero sample (`u32::MAX`: none), the gaps over `GAP_MAX_MS` between two
    /// samples (or the start and the first), and the longest gap (ms).
    off: u16,
    gaps: u16,
    lowest: u32,
    longest_ms: u32,
}

/// No run of samples on target (`Watch::run_since`).
const NO_RUN: u32 = u32::MAX;

impl Watch {
    /// A watch of `clock` (kHz) started at `now_ms` (the clock request answered).
    pub const fn new(clock: u32, now_ms: u64) -> Self {
        Self {
            clock,
            started_ms: now_ms,
            last_ms: 0,
            counted_ms: 0,
            arrival: Arrival::new(),
            run_since: NO_RUN,
            samples: 0,
            gapped: false,
            khz: 0,
            low: u32::MAX,
            high: 0,
            at: u32::MAX,
            off: 0,
            lowest: u32::MAX,
            gaps: 0,
            longest_ms: 0,
        }
    }

    /// A sample is due: none yet, or `ARRIVAL_GAP_MS` since the last.
    pub fn due(&self, now_ms: u64) -> bool {
        let last = self.started_ms + u64::from(self.last_ms);
        self.samples == 0 || now_ms.saturating_sub(last) >= u64::from(ARRIVAL_GAP_MS)
    }

    /// One counter sample (`khz`, 0: no reading) taken at `now_ms`.
    pub fn feed(&mut self, now_ms: u64, khz: u32) -> Step {
        let elapsed = now_ms
            .saturating_sub(self.started_ms)
            .min(u64::from(u32::MAX)) as u32;
        let gap = elapsed.saturating_sub(self.last_ms);
        self.longest_ms = self.longest_ms.max(gap);
        if gap > GAP_MAX_MS {
            self.gaps = self.gaps.saturating_add(1);
            self.arrival = Arrival::new();
            self.counted_ms = self.counted_ms.saturating_add(ARRIVAL_GAP_MS);
        } else {
            self.counted_ms = self.counted_ms.saturating_add(gap);
        }
        self.last_ms = elapsed;
        self.samples = self.samples.saturating_add(1);
        self.khz = khz;
        let clock = self.clock;
        if khz != 0 {
            self.lowest = self.lowest.min(khz);
            self.off = self.off.saturating_add(u16::from(!within(clock, khz)));
        }
        if khz != 0 && within(clock, khz) {
            if self.run_since == NO_RUN {
                self.run_since = elapsed;
            }
        } else {
            self.run_since = NO_RUN;
        }
        if khz != 0 && u64::from(khz.abs_diff(clock)) * 100 <= u64::from(clock) {
            self.low = self.low.min(khz);
            self.high = self.high.max(khz);
        }
        if khz == 0 {
            // No reading: neither an arrival (`Arrival` takes a 0 as one at or below
            // `FFR_LIMIT_KHZ`) nor part of a stable stretch, which starts again after it.
            self.arrival = Arrival::new();
        } else if self.arrival.feed(clock, khz, elapsed) {
            self.at = elapsed;
            return Step::Arrived;
        }
        if self.counted_ms >= ARRIVAL_MS || elapsed >= WATCH_LIMIT_MS {
            if self.starved_on_target(elapsed) {
                self.at = elapsed;
                self.gapped = true;
                return Step::Arrived;
            }
            Step::NotArrived
        } else {
            Step::Wait
        }
    }

    /// At the end of a watch that a busy node lock starved (at least one gap over
    /// `GAP_MAX_MS`, so `Arrival`'s stretch kept starting again): the samples seen show the
    /// clock arrived when the last run of samples within 0.2 % spans at least
    /// `ARRIVAL_STABLE_MS` in real time (so at least two of them) and nothing outside 0.2 %
    /// (and no 0) came after its first sample. A dip later is hold sampling's to see
    /// (`SAMPLE_LOW`). No such run: not arrived, as before.
    fn starved_on_target(&self, elapsed: u32) -> bool {
        self.gaps > 0
            && self.run_since != NO_RUN
            && elapsed.saturating_sub(self.run_since) >= ARRIVAL_STABLE_MS
    }

    /// The watch arrived by `starved_on_target`, not by `Arrival` (`RUNG_GAPS`).
    pub const fn gapped(&self) -> bool {
        self.gapped
    }

    /// `RUNG_GAPS`' values: the ms from the first sample of the run on target to the
    /// arrival, the gaps over `GAP_MAX_MS`, the longest gap (ms).
    pub const fn gap_notes(&self) -> [u32; 3] {
        let run = if self.run_since == NO_RUN || self.at == u32::MAX {
            0
        } else {
            self.at - self.run_since
        };
        [run, self.gaps as u32, self.longest_ms]
    }

    /// `RUNG_ARRIVAL`'s values after the rung: ms to the arrival (`u32::MAX`: none), the last
    /// sample, the samples taken, the lowest and highest within 1 % (0 / 0: none).
    pub const fn notes(&self) -> [u32; 5] {
        let low = if self.high == 0 { 0 } else { self.low };
        [self.at, self.khz, self.samples as u32, low, self.high]
    }

    /// `RUNG_WATCH`'s values (noted only for a move that did not arrive): the non-zero samples
    /// outside 0.2 % of the clock, the lowest non-zero sample (0: none), the gaps over
    /// `GAP_MAX_MS`, the longest gap (ms).
    pub const fn watch_notes(&self) -> [u32; 4] {
        let lowest = if self.lowest == u32::MAX {
            0
        } else {
            self.lowest
        };
        [self.off as u32, lowest, self.gaps as u32, self.longest_ms]
    }
}

/// Which move of a limit change (`Rtos::follow_limit`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Leg {
    /// From the rung held to the rung the limit (or idle) asks for (`LIMIT_DONE`).
    Limit,
    /// The way back to the rung held before, after a limit move that was sent and failed
    /// (`LIMIT_BACK`).
    Back,
}

/// One limit change in progress: its two rungs and what the end needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LimitLeg {
    pub leg: Leg,
    /// The rung held before the change.
    pub from: usize,
    /// The rung the limit asked for.
    pub to: usize,
    /// The plan's ceiling for both moves (`MoveCheck::Limit`).
    pub ceiling: usize,
    /// The application clock limit the change was made under (`Blocked`).
    pub limit: Option<u32>,
    /// The change was the idle drop's (`failed_down`).
    pub idle: bool,
}

impl LimitLeg {
    /// The way back from `to` to `from`, after this limit move.
    pub const fn back(self) -> Self {
        Self {
            leg: Leg::Back,
            ..self
        }
    }

    /// (from, to) of this leg's own move.
    pub const fn rungs(&self) -> (usize, usize) {
        match self.leg {
            Leg::Limit => (self.from, self.to),
            Leg::Back => (self.to, self.from),
        }
    }
}

/// How a leg's move ended (`Moved`, or an error).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LegEnd {
    Arrived,
    /// A limit move up whose clock stayed just under the rung, taken as arrived
    /// (`gp100_held_low`).
    HeldLow,
    Sent(Outcome),
    NotSent,
    /// A request, a register read or the guard failed; `tripped`: the guard latched.
    Error {
        tripped: bool,
    },
}

impl LegEnd {
    /// Whether the card is known to be at the rung recorded after this leg (`AfterLeg::rung`,
    /// or the one before where that is None), `known` being the same before it. A move that was
    /// sent and missed records the rung it asked for, and one that failed in an error keeps the
    /// rung it left although part of it may have been set: neither is known. Nothing set: as
    /// before.
    pub const fn rung_known(self, known: bool) -> bool {
        match self {
            Self::Arrived | Self::HeldLow => true,
            Self::NotSent => known,
            Self::Sent(_) | Self::Error { .. } => false,
        }
    }
}

/// Whether a way down that starts at `rung` can still end clean (`Rtos::walk_down`): from rung
/// 0 nothing is sent, so nothing would show that the card is there.
pub const fn way_down_clean(rung: usize, known: bool) -> bool {
    rung != 0 || known
}

/// What follows a leg (`after_leg`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Then {
    /// The rung is held.
    Hold,
    /// The move up arrived: `UpFailures::arrived_up`, the rung held.
    ArrivedUp,
    /// The move up was taken as arrived, held low (`gp100_held_low`): the rung held, no way
    /// back, no lowered ceiling, and the failed-moves-up count kept as it was.
    HeldLow,
    /// Nothing was set: the rung asked for is blocked until the limit changes.
    Block,
    /// One checked move back (`LimitLeg::back`).
    Back,
    /// The way back arrived: the failed rung blocked, the ceiling lowered (up) or
    /// `failed_down` (down).
    BackHeld,
    /// The failure path (`release`).
    Release,
    /// The guard latched: left to the hold tick (`end_tripped`).
    Tripped,
}

/// The end of a leg: the rung the card is taken to be at now (None: unchanged), the outcome
/// noted (`LIMIT_DONE` for the limit move, `LIMIT_BACK` for the way back), and what follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AfterLeg {
    pub rung: Option<usize>,
    pub code: u32,
    pub then: Then,
}

/// `AfterLeg` of `leg` that ended in `end`, as `Rtos::follow_limit` decided in one tick:
/// - limit move: arrived 0 (held); held low 5 (held, `gp100_held_low`); sent and not
///   arrived 1, rails 2: the way back when
///   `after_limit_move` says so, the failure path otherwise, the card taken as at `to`
///   either way; refused unsent 3 (blocked); an error 4 (the rung unchanged; the failure
///   path unless the guard latched);
/// - way back: arrived 0 (`from` held, the failed rung blocked); otherwise its outcome, the
///   failure path from `rung_after_failed_back`; an error 4 as above.
pub const fn after_leg(leg: LimitLeg, end: LegEnd) -> AfterLeg {
    let (from, to) = (leg.from, leg.to);
    match leg.leg {
        Leg::Limit => match end {
            LegEnd::Arrived => AfterLeg {
                rung: Some(to),
                code: 0,
                then: if to > from {
                    Then::ArrivedUp
                } else {
                    Then::Hold
                },
            },
            LegEnd::HeldLow => AfterLeg {
                rung: Some(to),
                code: HELD_LOW_CODE,
                then: Then::HeldLow,
            },
            LegEnd::Sent(outcome) => {
                let code = if matches!(outcome, Outcome::Rails) {
                    2
                } else {
                    1
                };
                let then = match after_limit_move(from, to, outcome) {
                    AfterLimitMove::Back => Then::Back,
                    _ => Then::Release,
                };
                AfterLeg {
                    rung: Some(to),
                    code,
                    then,
                }
            }
            LegEnd::NotSent => AfterLeg {
                rung: None,
                code: 3,
                then: Then::Block,
            },
            LegEnd::Error { tripped } => failed_leg(tripped),
        },
        Leg::Back => {
            let outcome = match end {
                // Not reached: the way back is a move down, never held low.
                LegEnd::Arrived | LegEnd::HeldLow => Outcome::Arrived,
                LegEnd::Sent(outcome) => outcome,
                LegEnd::NotSent => Outcome::NotSent,
                LegEnd::Error { tripped } => return failed_leg(tripped),
            };
            if hold_after_fallback(outcome) {
                AfterLeg {
                    rung: Some(from),
                    code: 0,
                    then: Then::BackHeld,
                }
            } else {
                AfterLeg {
                    rung: Some(rung_after_failed_back(from, to, outcome)),
                    code: outcome as u32,
                    then: Then::Release,
                }
            }
        }
    }
}

/// `LIMIT_DONE`'s outcome for a move up taken as arrived, held low (`gp100_held_low`).
pub const HELD_LOW_CODE: u32 = 5;

/// A leg that ended in an error: code 4, the rung unchanged.
const fn failed_leg(tripped: bool) -> AfterLeg {
    AfterLeg {
        rung: None,
        code: 4,
        then: if tripped {
            Then::Tripped
        } else {
            Then::Release
        },
    }
}

/// What a hold tick does (`Rtos::hold_tick`) with a move in its watch or not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TickWork {
    /// Take the watch's next sample (when `Watch::due`).
    pub sample: bool,
    /// The hold's own work: the time limit, the controllers, the look for work, the limit
    /// (`follow_limit`, which may start a move) and the hold's samples.
    pub hold: bool,
}

/// While a move is watched only the watch goes on: no second move for the card, no time limit
/// walk down in the middle of a move. A limit, idle or wake change that came meanwhile is
/// taken up by the first tick after the watch (the same tick when the watch ends in it). The
/// guard check and a latched guard come before both, as before.
pub const fn tick_work(watching: bool) -> TickWork {
    TickWork {
        sample: watching,
        hold: !watching,
    }
}

#[cfg(test)]
#[path = "gp100_move_watch_tests.rs"]
mod tests;
