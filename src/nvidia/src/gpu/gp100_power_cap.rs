//! GP100 (Tesla P100): the board power cap (`nvidia-smi -pl <W>`) as a host-side governor on top
//! of the application clock limit (module parameter `gp100_pwr_cap`, report 41).
//!
//! NVIDIA's own power policies (PMGR class 0x29) halt the PMU firmware under our plan (report 37
//! addendum B), so the cap is kept by the host: from the board power NVIDIA's firmware measures
//! (the 1 s PMGR status reading, `gp100_pmgr`), the governor lowers a ceiling over the plan's
//! rungs one rung at a time, and the application clock limit's own checked moves
//! (`gp100_app_clock::target_rung`, `Rtos::follow_limit`) take the card there. Nothing here
//! writes a register or asks for a voltage: the governor only ever lowers the rung the limit
//! moves aim at, never below the floor rung (`gp100_app_clock::floor_rung`, 797 MHz) and never
//! above the rung they would hold without it.
//!
//! The rules (`Governor::tick`, once a second with the reading):
//! - active only with a cap below the default (`active_cap`) and a live reading;
//! - the mean of the last `WINDOW` readings, taken with the card settled at one rung (a rung
//!   change or a move in its watch starts the window again, so the governor acts at most once
//!   per `WINDOW` seconds after the card arrived);
//! - mean above the cap: the ceiling one rung below the rung held, or below the ceiling in
//!   force when the card is still above that one (the move down was refused, or did not land:
//!   a move under way fills no window). It then goes on down every `WINDOW` seconds, so that
//!   the limit moves get another target; asking for the refused rung again would leave the
//!   card over the cap. At the floor rung, hold and warn once per stay there;
//! - mean below the cap by `UP_MARGIN_MW` for `UP_HOLD_S` seconds with the card at the
//!   ceiling: one rung up (`UP_HOLD_BACK_S` into the rung the governor last left for being
//!   over: no hunting between two rungs); up to the rung held without the cap: released;
//! - the reading lost for `LOST_S` seconds: hold the ceiling (never raise) and warn once;
//! - the cap cleared or set to the default: the ceiling released at once.

/// Readings averaged (1 s apart): a clock move takes about 3 s, so with the window starting
/// again at every rung change the governor acts at most every 5 s after the card arrived.
pub const WINDOW: usize = 5;
/// Below the cap by at least this (mW) before a step up (one rung near the top is about 3 to
/// 6 W on these cards under load; 10 W keeps the rung above from going over at once).
pub const UP_MARGIN_MW: u32 = 10_000;
/// Seconds below the cap by the margin, at the ceiling, before a step up.
pub const UP_HOLD_S: u32 = 20;
/// The same, into the rung the governor last stepped down from for being over the cap.
pub const UP_HOLD_BACK_S: u32 = 120;
/// Seconds without a reading before the governor holds and warns.
pub const LOST_S: u32 = 3;

/// The cap the governor keeps (mW): the limit `nvidia-smi -pl` set when it is below the
/// board's default (None: no cap, or the default itself or above).
pub const fn active_cap(limit_mw: u32, default_mw: u32) -> Option<u32> {
    if limit_mw > 0 && limit_mw < default_mw {
        Some(limit_mw)
    } else {
        None
    }
}

/// One second's input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    /// `active_cap` of the limit in force.
    pub cap_mw: Option<u32>,
    /// The board power reading (None: none this second, or not live).
    pub reading_mw: Option<u32>,
    /// The rung the card holds.
    pub held: usize,
    /// The rung the limit moves would hold without the governor: the application clock
    /// limit's rung, at most the plan's ceiling as failed moves lowered it, not below the floor
    /// (`gp100_app_clock::target_rung` with idle false).
    pub free: usize,
    /// `gp100_app_clock::floor_rung`.
    pub floor: usize,
    /// No limit move in its watch, and the card at a rung of the plan.
    pub settled: bool,
}

/// What a tick decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    /// Nothing changed.
    None,
    /// Over the cap: the ceiling went from `from` to `to` (one rung).
    Down {
        from: usize,
        to: usize,
        mean_mw: u32,
    },
    /// Below the cap by the margin long enough: the ceiling went up one rung.
    Up {
        from: usize,
        to: usize,
        mean_mw: u32,
    },
    /// The ceiling was released: the cap was cleared (`mean_mw` 0) or a step up reached the
    /// rung held without the governor.
    Released { mean_mw: u32 },
    /// Over the cap at the floor rung: held there (once per stay).
    Floor { rung: usize, mean_mw: u32 },
    /// No reading for `LOST_S` seconds: the ceiling is held, never raised (once per loss).
    Lost { ceiling: Option<usize> },
}

/// No rung (`Governor`'s compact fields).
const NONE: u16 = u16::MAX;

fn compact(rung: usize) -> u16 {
    rung.min(usize::from(NONE - 1)) as u16
}

fn wide(rung: u16) -> Option<usize> {
    (rung != NONE).then_some(usize::from(rung))
}

/// The governor of one GPU. Compact (rungs as u16, `NONE` for none) so that the kernel's
/// field-by-field initialisation copies a small value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Governor {
    /// The cap in force at the last tick (0: none).
    cap_mw: u32,
    window: [u32; WINDOW],
    ceiling: u16,
    held: u16,
    /// The rung the last step down left.
    over_rung: u16,
    below_s: u16,
    lost_s: u16,
    count: u8,
    next: u8,
    lost_warned: bool,
    floor_warned: bool,
}

impl Default for Governor {
    fn default() -> Self {
        Self::NEW
    }
}

impl Governor {
    pub const NEW: Self = Self {
        cap_mw: 0,
        window: [0; WINDOW],
        ceiling: NONE,
        held: NONE,
        over_rung: NONE,
        below_s: 0,
        lost_s: 0,
        count: 0,
        next: 0,
        lost_warned: false,
        floor_warned: false,
    };

    /// The governor's ceiling (None: released).
    pub fn ceiling(&self) -> Option<usize> {
        wide(self.ceiling)
    }

    /// The ceiling the limit moves use: `ceiling` (the plan's, lowered by failed moves) at
    /// most the governor's.
    pub fn apply(&self, ceiling: usize) -> usize {
        self.ceiling().map_or(ceiling, |own| ceiling.min(own))
    }

    fn restart(&mut self) {
        self.count = 0;
        self.next = 0;
        self.below_s = 0;
    }

    fn mean(&self) -> u32 {
        let count = usize::from(self.count).max(1);
        let sum: u64 = self.window[..count].iter().map(|&mw| u64::from(mw)).sum();
        (sum / count as u64) as u32
    }

    pub fn tick(&mut self, input: Input) -> Decision {
        let Some(cap) = input.cap_mw else {
            let released = self.ceiling != NONE;
            *self = Self::NEW;
            return if released {
                Decision::Released { mean_mw: 0 }
            } else {
                Decision::None
            };
        };
        if self.cap_mw != cap {
            self.cap_mw = cap;
            self.restart();
            self.over_rung = NONE;
            self.floor_warned = false;
        }
        let Some(reading) = input.reading_mw else {
            self.restart();
            self.lost_s = self.lost_s.saturating_add(1);
            if u32::from(self.lost_s) >= LOST_S && !self.lost_warned {
                self.lost_warned = true;
                return Decision::Lost {
                    ceiling: self.ceiling(),
                };
            }
            return Decision::None;
        };
        self.lost_s = 0;
        self.lost_warned = false;
        // Idle (below the floor: the idle drop) or a move under way: the reading says nothing
        // about the ceiling.
        if !input.settled || input.held < input.floor {
            self.restart();
            self.held = NONE;
            return Decision::None;
        }
        let held = compact(input.held);
        if held != self.held {
            self.restart();
            self.held = held;
            if input.held > input.floor {
                // Off the floor: the next stay there that is over the cap warns again. (Idle
                // and moves return above, so coming back to the floor from them does not.)
                self.floor_warned = false;
            }
        }
        self.window[usize::from(self.next)] = reading;
        self.next = ((usize::from(self.next) + 1) % WINDOW) as u8;
        self.count = (self.count + 1).min(WINDOW as u8);
        if usize::from(self.count) < WINDOW {
            return Decision::None;
        }
        let mean = self.mean();
        let effective = self.apply(input.free);
        let base = input.held.min(effective);
        if mean > cap {
            self.below_s = 0;
            if base <= input.floor {
                if self.floor_warned {
                    return Decision::None;
                }
                self.floor_warned = true;
                return Decision::Floor {
                    rung: base,
                    mean_mw: mean,
                };
            }
            let to = base - 1;
            self.ceiling = compact(to);
            self.over_rung = compact(base);
            self.restart();
            return Decision::Down {
                from: base,
                to,
                mean_mw: mean,
            };
        }
        let bound = self.ceiling != NONE && input.held == effective;
        if !bound || mean.saturating_add(UP_MARGIN_MW) > cap {
            self.below_s = 0;
            return Decision::None;
        }
        self.below_s = self.below_s.saturating_add(1);
        let need = if wide(self.over_rung) == Some(effective + 1) {
            UP_HOLD_BACK_S
        } else {
            UP_HOLD_S
        };
        if u32::from(self.below_s) < need {
            return Decision::None;
        }
        let to = effective + 1;
        self.restart();
        self.floor_warned = false;
        if to >= input.free {
            self.ceiling = NONE;
            return Decision::Released { mean_mw: mean };
        }
        self.ceiling = compact(to);
        Decision::Up {
            from: effective,
            to,
            mean_mw: mean,
        }
    }
}

#[cfg(test)]
#[path = "gp100_power_cap_tests.rs"]
mod tests;
