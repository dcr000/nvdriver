//! GP100 (Tesla P100): when the clock plan runs on a plain load (no `gp100_pmu_*` parameter).
//!
//! The plan is the sequence `gp100_pmu_rtos=4 gp100_pmu_step=15 gp100_pmu_perf=1
//! gp100_pmu_hub=1` gives (`Settings::PLAN`). The four parameters default to `AUTO` (not given):
//! - one or more of them given: every one as given, the others 0, which is what each value meant
//!   before `AUTO` existed (`Choice::Given`; `gp100_pmu_rtos=0` alone switches the plan off);
//! - none given: `Settings::PLAN` when this card passes the checks the plan itself makes today
//!   before it sends anything (`check_card`: a card with a built-in plan at its PCI address with
//!   the `gp100_pmu_plan_top` in force; `check_image`: its private per-card file
//!   `nvidia-rs/gp100-replay-<bus>.bin` installed and passing `gp100_replay::Image::parse`, every
//!   record by position and CRC32); otherwise `Settings::OFF`, the default before `AUTO` (no
//!   PMU RTOS, boot clocks), with the reason (`Refusal`) for one info line per device and bind.
//!
//! Only the choice is made here. The settings chosen go down the same code as the explicit
//! parameters, which makes every check of its own again (the file is requested and parsed again
//! by the step, the card's plan looked up again at allocation), so the automatic path adds checks
//! and removes none. Pure decisions; the kernel (`adapter_start.rs`) supplies the address and
//! the file.

use super::{
    gp100_ladder::{self, PlanTop, Source},
    gp100_replay::Image,
};

/// The default of `gp100_pmu_rtos`, `gp100_pmu_step`, `gp100_pmu_perf` and `gp100_pmu_hub`: not
/// given. No value of any of the four had a meaning at `u32::MAX` (the RTOS mode refused the
/// start, the others were refused with nothing sent).
pub const AUTO: u32 = u32::MAX;

/// Bring-up note of the choice: 0 given, 1 the plan, 0x100 + `Why` the boot clocks.
pub const NOTE_CHOICE: u32 = 0x4c47_0307;

/// Bit in the per-device and per-bind "already logged" mask the GP100 runtime fallbacks use
/// (`gp100_fallback::Fallback::bit` takes bits 1..4).
pub const INFO_BIT: u32 = 1 << 16;

/// The four parameters that select the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    pub rtos: u32,
    pub step: u32,
    pub perf: u32,
    pub hub: u32,
}

impl Settings {
    /// No PMU RTOS: the default before `AUTO` (boot clocks).
    pub const OFF: Self = Self {
        rtos: 0,
        step: 0,
        perf: 0,
        hub: 0,
    };
    /// The clock plan: `gp100_pmu_rtos=4 gp100_pmu_step=15 gp100_pmu_perf=1 gp100_pmu_hub=1`.
    pub const PLAN: Self = Self {
        rtos: 4,
        step: 15,
        perf: 1,
        hub: 1,
    };

    /// None of the four was given.
    pub const fn all_auto(self) -> bool {
        self.rtos == AUTO && self.step == AUTO && self.perf == AUTO && self.hub == AUTO
    }

    /// Every `AUTO` as 0, the default before `AUTO`; given values unchanged.
    pub const fn explicit(self) -> Self {
        const fn given(value: u32) -> u32 {
            if value == AUTO {
                0
            } else {
                value
            }
        }
        Self {
            rtos: given(self.rtos),
            step: given(self.step),
            perf: given(self.perf),
            hub: given(self.hub),
        }
    }
}

/// Why a card keeps its boot clocks on a plain load (the `reason` of the info line).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Why {
    /// The PCI address could not be read.
    Address = 1,
    /// No built-in plan for the card at this address.
    Card = 2,
    /// `gp100_pmu_plan_top` is a value the plan refuses.
    PlanTop = 3,
    /// The private file could not be loaded (detail: the errno, -2 not installed).
    File = 4,
    /// The private file fails its checks (detail: `gp100_replay::ImageError::code`).
    Image = 5,
    /// The per-device record of the choice is full (the kernel's slots).
    Slot = 6,
    /// Not the board the ladders were made on (`gp100_ladder::ladder_board`; detail: vendor
    /// << 16 | device, 0 when the ids could not be read).
    Board = 7,
    /// The recorded per-card tables are withheld (`gp100_pmu_ladder=1`; detail: packed
    /// address, as `Card`).
    LadderOff = 8,
    /// `gp100_pmu_ladder` is a value this code refuses (detail: the value as given).
    LadderValue = 9,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub why: Why,
    pub detail: u32,
}

impl Refusal {
    pub const fn new(why: Why, detail: u32) -> Self {
        Self { why, detail }
    }
}

/// What a bring-up runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    /// One or more of the four given: `Settings::explicit` of them.
    Given(Settings),
    /// None given and the card passed the checks: `Settings::PLAN`.
    Plan,
    /// None given and the card did not pass: `Settings::OFF`.
    Boot(Refusal),
}

impl Choice {
    pub const fn settings(self) -> Settings {
        match self {
            Self::Given(settings) => settings,
            Self::Plan => Settings::PLAN,
            Self::Boot(_) => Settings::OFF,
        }
    }

    /// The value of `NOTE_CHOICE`.
    pub const fn note(self) -> u32 {
        match self {
            Self::Given(_) => 0,
            Self::Plan => 1,
            Self::Boot(refusal) => 0x100 + refusal.why as u32,
        }
    }
}

/// The choice for the four parameters as loaded (`AUTO` where not given). `check` (the card and
/// its file) runs only when none was given, so an explicit load requests nothing more than
/// before.
pub fn choose(given: Settings, check: impl FnOnce() -> Result<(), Refusal>) -> Choice {
    if !given.all_auto() {
        return Choice::Given(given.explicit());
    }
    match check() {
        Ok(()) => Choice::Plan,
        Err(refusal) => Choice::Boot(refusal),
    }
}

/// The card part of the checks: the condition under which `RtosStorage::allocate` finds a plan
/// for `gp100_pmu_perf=1` (an address read, the board the ladders were made on, `ids` as
/// (vendor, device), `gp100_pmu_plan_top` accepted, a plan at the address; `gp100_pmu_ladder`
/// 0, so the recorded per-card tables are allowed). The card's own rail limits are checked
/// later, before the first voltage request (`gp100_ladder::ladder_fits`).
pub fn check_card(
    address: Option<(u16, u8, u8, u8)>,
    ids: (u16, u16),
    plan_top: u32,
) -> Result<(), Refusal> {
    check_card_with_ladder(address, ids, plan_top, 0)
}

/// `check_card` with `gp100_pmu_ladder` as given (0: recorded tables, 1: withheld, other:
/// refused). An address that matches a recorded card is still not an identity; `1` withholds
/// the recorded tables for every card.
pub fn check_card_with_ladder(
    address: Option<(u16, u8, u8, u8)>,
    ids: (u16, u16),
    plan_top: u32,
    ladder_parameter: u32,
) -> Result<(), Refusal> {
    let (domain, bus, device, function) = address.ok_or(Refusal::new(Why::Address, 0))?;
    let (vendor, device_id) = ids;
    if !gp100_ladder::ladder_board(vendor, device_id) {
        let detail = u32::from(vendor) << 16 | u32::from(device_id);
        return Err(Refusal::new(Why::Board, detail));
    }
    let packed = u32::from(domain) << 16
        | u32::from(bus) << 8
        | u32::from(device & 0x1f) << 3
        | u32::from(function & 7);
    match Source::from_parameter(ladder_parameter) {
        Some(Source::Recorded) => {}
        Some(Source::Off) => return Err(Refusal::new(Why::LadderOff, packed)),
        None => return Err(Refusal::new(Why::LadderValue, ladder_parameter)),
    }
    let top = PlanTop::from_parameter(plan_top).ok_or(Refusal::new(Why::PlanTop, plan_top))?;
    gp100_ladder::plan(domain, bus, device, function, top)
        .map(|_| ())
        .ok_or(Refusal::new(Why::Card, packed))
}

/// The file part: the private per-card file as the loader returned it (bytes or errno), checked
/// as the step checks it before its first request (`gp100_replay::Image::parse`).
pub fn check_image(file: Result<&[u8], i32>) -> Result<(), Refusal> {
    let bytes = file.map_err(|errno| Refusal::new(Why::File, errno as u32))?;
    Image::parse(bytes)
        .map(|_| ())
        .map_err(|error| Refusal::new(Why::Image, error.code()))
}

#[cfg(test)]
#[path = "gp100_plan_default_tests.rs"]
mod tests;
