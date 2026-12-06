//! GP100 (Tesla P100): the application clock limit (`nvidia-smi -ac 715,<MHz>`, `-rac`) on a
//! card that holds the clock plan (`gp100_ladder::Plan`).
//!
//! What nvidia-smi sends, as NVIDIA's 580 driver answered it on both P100s (`-ac`, `-rac`):
//! 1. `0x2080a0a4` (vpstates info, `vpstates_info`) and `0x2080a0a6` (vpstates control,
//!    `vpstates_control`): the seven vpstates, the same on both cards;
//! 2. `0x2080e0a6` (vpstates control, set; 34720 bytes): the control as read, with vpstate 0's
//!    GPC value (`APP_CLOCK_OFFSET`) replaced by the clock asked for, in MHz of the plan's
//!    (doubled) GPC clock: `-ac 715,1113` sends 2227, `-rac` sends 2379 (`DEFAULT_MHZ2`, the
//!    default applications clock nvidia-smi shows as 1189 MHz). The answer echoes the input;
//! 3. `0x2080a084` (4 bytes, `0x01000001`, already answered so);
//! 4. `0x2080e086` (3 bytes): `01 01 00` after `-ac`, `00 01 00` after `-rac` (byte 0: the
//!    limit is in force, `ENABLE_OFFSET`); the answer echoes the input.
//!
//! Which values nvidia-smi accepts comes from `0x2080901a` (`frequency_list`): 150 GPC
//! frequencies in MHz of the doubled clock, the same on both cards.
//!
//! The limit is a plan rung (`limit_rung`): the highest rung at or below the plan's held rung
//! whose GPC clock (kHz, doubled) is at or below the limit; rung 0 below the lowest. Nothing
//! here sends anything; the kernel's hold tick does the move with the plan's own checked moves.

use super::gp100_ladder::{Outcome, Plan, Rung};

/// The default applications clock in MHz of the doubled GPC clock (1189.5 MHz shown as 1189).
pub const DEFAULT_MHZ2: u16 = 2379;

/// Vpstates control (`0x2080a0a6` / `0x2080e0a6`): header bytes, entry stride, entry count.
pub const CONTROL_HEADER: usize = 0x28;
pub const CONTROL_STRIDE: usize = 0x88;
/// Vpstates info (`0x2080a0a4`): header bytes, entry stride.
pub const INFO_HEADER: usize = 0x4c;
pub const INFO_STRIDE: usize = 0x108;
/// Vpstates the card has (mask 0x7f).
pub const VPSTATES: usize = 7;
/// Clock slots per vpstate with a value on these cards.
pub const SLOTS: usize = 6;
/// Byte offset of slot 0's first value inside an entry (both layouts); a slot is 4 bytes in the
/// control (two u16) and 8 bytes in the info (four u16).
pub const SLOT_BASE: usize = 6;
/// The vpstate 0 GPC value nvidia-smi rewrites (control, absolute offset).
pub const APP_CLOCK_OFFSET: usize = CONTROL_HEADER + SLOT_BASE;
/// `0x2080e086` byte 0: 1 while the limit is in force.
pub const ENABLE_OFFSET: usize = 0;
/// Sizes of the controls (the RM method table's parameter sizes).
pub const CONTROL_BYTES: usize = 34720;
pub const INFO_BYTES: usize = 67396;
pub const ENABLE_BYTES: usize = 3;
pub const FREQUENCY_BYTES: usize = 2052;

/// The vpstates as NVIDIA's driver reports them on both P100s: per vpstate, per slot, the four
/// info values (the control carries the first two). 0: no value.
#[rustfmt::skip]
pub const VPSTATE_VALUES: [[[u16; 4]; SLOTS]; VPSTATES] = {
    const Z: [u16; 4] = [0; 4];
    const fn all(value: u16) -> [u16; 4] {
        [value; 4]
    }
    [
        [all(2379), Z, Z, all(715), Z, Z],
        [all(2379), Z, Z, Z, Z, Z],
        [all(2657), Z, Z, Z, Z, Z],
        [all(2657), Z, Z, Z, Z, Z],
        [Z, all(810), all(810), all(715), all(810), all(810)],
        [Z, [1544, 1088, 1544, 1544], [1544, 1088, 1544, 1544], all(715),
            [1670, 1215, 1670, 1670], all(1080)],
        [Z, [1544, 1088, 1544, 1544], [1544, 1088, 1544, 1544], all(715),
            [1670, 1215, 1670, 1670], all(1296)],
    ]
};

/// The info header words other than the version and mask (offset, little-endian word): two
/// counts and the vpstate index of each named vpstate (0xff: none).
pub const INFO_HEADER_WORDS: [(usize, u32); 9] = [
    (0x24, 0x30),
    (0x28, 0x0a),
    (0x2c, 0xffff_ffff),
    (0x30, 0xffff_ffff),
    (0x34, 0xffff_ffff),
    (0x38, 0x0604_ffff),
    (0x3c, 0x0302_0001),
    (0x40, 0xffff_ffff),
    (0x44, 0xffff_ffff),
];
/// Header word 0 of info and control, and the vpstate mask at byte 4.
pub const VERSION: u32 = 3;
/// The control's input word that asks for the default (1), and word 0 of that answer.
pub const DEFAULT_FLAG_OFFSET: usize = 0x24;
pub const DEFAULT_VERSION: u32 = 0xff;
pub const MASK: u32 = 0x7f;
/// Bytes 0 and 1 of every entry.
pub const ENTRY_HEAD: u16 = 0x0303;

/// `0x2080901a`: the GPC frequencies (MHz of the doubled clock) nvidia-smi offers.
#[rustfmt::skip]
pub const FREQUENCIES: [u16; 150] = [
    50, 75, 101, 126, 151, 177, 202, 227, 253, 278, 303, 329, 354, 379, 405, 430, 455, 480, 506,
    531, 556, 582, 607, 632, 658, 683, 708, 734, 759, 784, 810, 835, 860, 885, 911, 936, 961, 987,
    1012, 1037, 1063, 1088, 1113, 1139, 1164, 1189, 1215, 1240, 1265, 1290, 1316, 1341, 1366,
    1392, 1417, 1442, 1468, 1493, 1518, 1544, 1569, 1594, 1620, 1645, 1670, 1695, 1721, 1746,
    1771, 1797, 1822, 1847, 1873, 1898, 1923, 1949, 1974, 1999, 2025, 2050, 2075, 2100, 2126,
    2151, 2176, 2202, 2227, 2252, 2278, 2303, 2328, 2354, 2379, 2404, 2430, 2455, 2480, 2505,
    2531, 2556, 2581, 2607, 2632, 2657, 2683, 2708, 2733, 2759, 2784, 2809, 2835, 2860, 2885,
    2910, 2936, 2961, 2986, 3012, 3037, 3062, 3088, 3113, 3138, 3164, 3189, 3214, 3240, 3265,
    3290, 3315, 3341, 3366, 3391, 3417, 3442, 3467, 3493, 3518, 3543, 3569, 3594, 3619, 3645,
    3670, 3695, 3720, 3746, 3771, 3796, 3822,
];

/// The application clock state of one GPU, as the controls set it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AppClock {
    /// The last vpstate 0 GPC value set (`0x2080e0a6`), MHz of the doubled clock.
    pub requested_mhz2: u16,
    /// `0x2080e086` byte 0.
    pub enabled: bool,
}

impl AppClock {
    pub const DEFAULT: Self = Self {
        requested_mhz2: DEFAULT_MHZ2,
        enabled: false,
    };

    /// The limit in force, kHz of the doubled GPC clock (None: none).
    pub const fn limit_khz(self) -> Option<u32> {
        if self.enabled {
            Some(self.requested_mhz2 as u32 * 1000)
        } else {
            None
        }
    }
}

impl Default for AppClock {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Why a set is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetRefused {
    /// Shorter than vpstate 0's control entry.
    Short,
    /// Vpstate 0 is not in the input's mask.
    NoVpstate0,
    /// Vpstate 0's GPC value is 0.
    Zero,
    /// Vpstate 0's GPC value is not in the frequency list (`FREQUENCIES`, `0x2080901a`), the
    /// only values nvidia-smi offers: refused, so that a value in the wrong unit never picks
    /// a rung.
    NotListed,
}

/// The GPC value (MHz of the doubled clock) a `0x2080e0a6` input asks for.
pub fn read_set(params: &[u8]) -> Result<u16, SetRefused> {
    if params.len() < CONTROL_HEADER + CONTROL_STRIDE {
        return Err(SetRefused::Short);
    }
    if params[4] & 1 == 0 {
        return Err(SetRefused::NoVpstate0);
    }
    let value = u16::from_le_bytes([params[APP_CLOCK_OFFSET], params[APP_CLOCK_OFFSET + 1]]);
    if value == 0 {
        return Err(SetRefused::Zero);
    }
    if !FREQUENCIES.contains(&value) {
        return Err(SetRefused::NotListed);
    }
    Ok(value)
}

/// `0x2080e086` byte 0 (None: the input is shorter than 3 bytes).
pub fn read_enable(params: &[u8]) -> Option<bool> {
    (params.len() >= ENABLE_BYTES).then(|| params[ENABLE_OFFSET] != 0)
}

fn zero(out: &mut [u8]) {
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(0);
    }
}

fn put16(out: &mut [u8], offset: usize, value: u16) {
    if let Some(bytes) = out.get_mut(offset..offset + 2) {
        bytes[0] = value as u8;
        bytes[1] = (value >> 8) as u8;
    }
}

fn put32(out: &mut [u8], offset: usize, value: u32) {
    put16(out, offset, value as u16);
    put16(out, offset + 2, (value >> 16) as u16);
}

/// The vpstates info (`0x2080a0a4`) into `out` (zeroed first). False when `out` is too short
/// for the seven entries.
pub fn vpstates_info(out: &mut [u8]) -> bool {
    if out.len() < INFO_HEADER + VPSTATES * INFO_STRIDE {
        return false;
    }
    zero(out);
    put32(out, 0, VERSION);
    put32(out, 4, MASK);
    for &(offset, word) in &INFO_HEADER_WORDS {
        put32(out, offset, word);
    }
    for (index, slots) in VPSTATE_VALUES.iter().enumerate() {
        let entry = INFO_HEADER + index * INFO_STRIDE;
        put16(out, entry, ENTRY_HEAD);
        for (slot, values) in slots.iter().enumerate() {
            for (k, &value) in values.iter().enumerate() {
                put16(out, entry + SLOT_BASE + 8 * slot + 2 * k, value);
            }
        }
    }
    true
}

/// The vpstates control (`0x2080a0a6`) into `out` (zeroed first), vpstate 0's GPC value set to
/// `requested_mhz2`. With `DEFAULT_FLAG_OFFSET` 1 in the input, NVIDIA's answer has word 0
/// `DEFAULT_VERSION` and the flag kept (recorded, nvidia-smi `-q -d CLOCK`); that call is
/// taken as the default applications clock's, so its GPC value is `DEFAULT_MHZ2`. (Recorded
/// only with no limit set, when both are 2379: which value it carries after `-ac` is
/// inferred.) False when `out` is too short for the seven entries.
pub fn vpstates_control(out: &mut [u8], requested_mhz2: u16) -> bool {
    if out.len() < CONTROL_HEADER + VPSTATES * CONTROL_STRIDE {
        return false;
    }
    let default = u32::from_le_bytes([
        out[DEFAULT_FLAG_OFFSET],
        out[DEFAULT_FLAG_OFFSET + 1],
        out[DEFAULT_FLAG_OFFSET + 2],
        out[DEFAULT_FLAG_OFFSET + 3],
    ]) == 1;
    zero(out);
    if default {
        put32(out, 0, DEFAULT_VERSION);
        put32(out, DEFAULT_FLAG_OFFSET, 1);
    } else {
        put32(out, 0, VERSION);
    }
    let requested_mhz2 = if default {
        DEFAULT_MHZ2
    } else {
        requested_mhz2
    };
    put32(out, 4, MASK);
    for (index, slots) in VPSTATE_VALUES.iter().enumerate() {
        let entry = CONTROL_HEADER + index * CONTROL_STRIDE;
        put16(out, entry, ENTRY_HEAD);
        for (slot, values) in slots.iter().enumerate() {
            put16(out, entry + SLOT_BASE + 4 * slot, values[0]);
            put16(out, entry + SLOT_BASE + 4 * slot + 2, values[1]);
        }
    }
    put16(out, APP_CLOCK_OFFSET, requested_mhz2);
    true
}

/// The frequency list (`0x2080901a`) into `out` (zeroed first): byte 2 the count, then one u32
/// per frequency. False when `out` is too short.
pub fn frequency_list(out: &mut [u8]) -> bool {
    if out.len() < 4 + 4 * FREQUENCIES.len() {
        return false;
    }
    zero(out);
    out[2] = FREQUENCIES.len() as u8;
    for (index, &mhz2) in FREQUENCIES.iter().enumerate() {
        put32(out, 4 + 4 * index, u32::from(mhz2));
    }
    true
}

/// The rung to hold: with no limit, `ceiling` (the rung the plan holds without one); with a
/// limit (kHz of the doubled GPC clock), the highest rung at or below `ceiling` whose GPC clock
/// is at or below it, rung 0 when even rung 0 is above it. `ceiling` past the ladder's end is
/// taken as its last rung.
pub fn limit_rung(rungs: &[Rung], ceiling: usize, limit_khz: Option<u32>) -> usize {
    let ceiling = ceiling.min(rungs.len().saturating_sub(1));
    let Some(limit) = limit_khz else {
        return ceiling;
    };
    (0..=ceiling)
        .rev()
        .find(|&index| rungs.get(index).is_some_and(|rung| rung.clocks[0] <= limit))
        .unwrap_or(0)
}

/// The lowest GPC clock (kHz of the doubled clock) an application clock limit holds: 797 MHz,
/// the lowest limit the fan service sets. A lower limit holds the floor rung
/// (`floor_rung`: card 0a 1569000, card 09 1518000). Reason: from the plan's top voltage,
/// clocks first, the low rungs do not settle (card test 2026-12-05: rung 3, 1113000, settled
/// 3 to 5 % above on both cards; 2026-12-04: 0a's 987000 settled at 998900), and the plan's
/// own moves only use rung 0, stage 1 and stage 2. Rung 0 stays reachable for the idle drop.
pub const LIMIT_FLOOR_KHZ: u32 = 1_594_000;

/// The floor rung: the highest rung at or below `LIMIT_FLOOR_KHZ` (rung 0 if none).
pub fn floor_rung(rungs: &[Rung]) -> usize {
    limit_rung(rungs, rungs.len().saturating_sub(1), Some(LIMIT_FLOOR_KHZ))
}

/// The rung a limit move aims at: `limit_rung` of the limit, at most `ceiling`; not below the
/// floor rung (`floor_rung`) unless `idle` (the idle drop to rung 0) or the ceiling itself is
/// lower.
pub fn target_rung(rungs: &[Rung], ceiling: usize, limit_khz: Option<u32>, idle: bool) -> usize {
    let to = limit_rung(rungs, ceiling, limit_khz);
    if idle {
        return to;
    }
    to.max(floor_rung(rungs)).min(ceiling)
}

/// The clock nvidia-smi shows for a rung's GPC clock (kHz of the doubled clock): half of it.
pub const fn shown_khz(doubled_khz: u32) -> u32 {
    doubled_khz / 2
}

/// What follows a limit move (`Rtos::follow_limit`), from its outcome and direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterLimitMove {
    /// Arrived: hold the rung moved to.
    Hold,
    /// Nothing was set: the rung held stays held, and the rung asked for is not tried again
    /// until the limit changes (`Blocked`).
    Stay,
    /// A move up was sent and did not arrive (or its rails did not read back), or a move down
    /// was sent and its clock did not arrive: one checked move back to the rung held before,
    /// as the plan's own stage 2 does (`gp100_ladder::AfterStage2::BackToStage1`); hold that
    /// rung when it arrives (`gp100_ladder::hold_after_fallback`). A move down goes clocks
    /// first and stops at the arrival watch, before its voltage request
    /// (`gp100_operating_point::triplet`), so the regulators are still at the rung held: the
    /// way back raises the clock at that voltage.
    Back,
    /// A move down whose clock arrived but whose rails did not read back: its voltage request
    /// was sent, the regulators may be anywhere between: the failure path (`release`).
    Release,
}

/// `AfterLimitMove` of a move from rung `from` to rung `to` that ended in `outcome`.
pub const fn after_limit_move(from: usize, to: usize, outcome: Outcome) -> AfterLimitMove {
    match outcome {
        Outcome::Arrived => AfterLimitMove::Hold,
        Outcome::NotSent => AfterLimitMove::Stay,
        Outcome::NotArrived | Outcome::Rails if to > from => AfterLimitMove::Back,
        Outcome::NotArrived => AfterLimitMove::Back,
        Outcome::Rails => AfterLimitMove::Release,
    }
}

/// The rung the card is taken to be at when the move back (`AfterLimitMove::Back`) from
/// `failed` to `before` did not arrive, for the failure path: `failed` when nothing of the
/// move back was set, otherwise `before` (as the plan's stage 2 fallback does).
pub const fn rung_after_failed_back(before: usize, failed: usize, back: Outcome) -> usize {
    match back {
        Outcome::NotSent => failed,
        _ => before,
    }
}

/// How long a lowered ceiling (`UpFailures`) and a blocked rung (`Blocked`) last (ms): then
/// the rung is tried again. A failure that depends on temperature or load (report 52: card 0a,
/// hot, did not keep 1265 MHz at 762.5 mV) should not cost the rung for the whole session; 10
/// minutes is long next to a load's warm-up and the governor's own steps (`UP_HOLD_BACK_S`
/// 120 s), so a rung that keeps failing is tried at most six times an hour, and
/// `MAX_UP_FAILURES` in a row still stop the moves up for good.
pub const COOLDOWN_MS: u64 = 600_000;

/// A rung the limit asked for that is not tried again while the application clock limit is
/// the one in force when it failed or was refused, for `COOLDOWN_MS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blocked {
    /// The rung that failed or was refused.
    pub rung: usize,
    /// The application clock limit then (kHz of the doubled clock; None: none).
    pub limit: Option<u32>,
    /// When it failed or was refused (ms on the monotonic clock).
    pub at_ms: u64,
}

impl Blocked {
    /// `COOLDOWN_MS` passed since it was blocked: the rung may be tried again.
    pub fn expired(self, now_ms: u64) -> bool {
        now_ms.saturating_sub(self.at_ms) >= COOLDOWN_MS
    }

    /// Still in force with this application clock limit (any other limit lifts it).
    pub fn holds(self, limit: Option<u32>) -> bool {
        self.limit == limit
    }

    /// A move to `to` under `limit` is not made.
    pub fn blocks(self, to: usize, limit: Option<u32>) -> bool {
        self.holds(limit) && self.rung == to
    }
}

/// Failed moves up in one hold (each with a way back that arrived) after which the limit
/// moves stop going up until the application clock limit changes.
pub const MAX_UP_FAILURES: u32 = 3;

/// The rung limit moves may go to at most after a move up to `failed` did not arrive and the
/// card went back to `held`: the rung below `failed`; when `failed` is the plan's stage 2
/// rung, the plan's stage 1 rung (where the plan itself falls back to) if that is above
/// `held`.
pub fn lowered_ceiling(plan: &Plan, held: usize, failed: usize) -> usize {
    if plan.high == Some(failed) && plan.top > held && plan.top < failed {
        return plan.top;
    }
    failed.saturating_sub(1)
}

/// What a failed move up changed (`UpFailures::failed_up`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterUpFailure {
    /// Limit moves go to this rung at most from now on.
    Lowered(usize),
    /// `MAX_UP_FAILURES` reached: no move up (and no idle drop) until the limit changes.
    Stopped,
}

/// The failed moves up of one hold: a lowered ceiling for the limit moves, and a count. Both
/// last until the application clock limit changes to a different value (`follow`; the same
/// value sent again, idle and wake keep them); the ceiling also lifts `COOLDOWN_MS` after it
/// was last lowered (`expire`), the count does not: `MAX_UP_FAILURES` failed moves up with no
/// move up arriving between them stop the moves up until the limit changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UpFailures {
    /// The application clock limit when they started.
    limit: Option<u32>,
    /// The highest rung a limit move may go to (`usize::MAX`: not lowered).
    ceiling: usize,
    /// Failed moves up since the last move up that arrived.
    failed: u32,
    /// The ceiling went below the floor rung (`floor_rung`): no move up either.
    floored: bool,
    /// When the ceiling was last lowered (ms on the monotonic clock).
    lowered_ms: u64,
}

impl UpFailures {
    pub const NONE: Self = Self {
        limit: None,
        ceiling: usize::MAX,
        failed: 0,
        floored: false,
        lowered_ms: 0,
    };

    /// Lifts everything when the application clock limit is not the one they started under.
    pub fn follow(&mut self, limit: Option<u32>) {
        if self.limit != limit {
            *self = Self::NONE;
            self.limit = limit;
        }
    }

    /// The plan's ceiling (`plan_rung`), lowered.
    pub fn ceiling(&self, plan_ceiling: usize) -> usize {
        plan_ceiling.min(self.ceiling)
    }

    /// No move up until the limit changes.
    pub fn stopped(&self) -> bool {
        self.failed >= MAX_UP_FAILURES || self.floored
    }

    /// Failed moves up since the last move up that arrived.
    pub fn failures(&self) -> u32 {
        self.failed
    }

    /// A move up arrived: the count starts again (the ceiling stays).
    pub fn arrived_up(&mut self) {
        self.failed = 0;
    }

    /// `COOLDOWN_MS` after the ceiling was last lowered, it lifts (the count stays): returns
    /// the ceiling that was lifted. Never once the moves up are stopped (`stopped`).
    pub fn expire(&mut self, now_ms: u64) -> Option<usize> {
        if self.ceiling == usize::MAX || self.stopped() {
            return None;
        }
        if now_ms.saturating_sub(self.lowered_ms) < COOLDOWN_MS {
            return None;
        }
        let lifted = self.ceiling;
        self.ceiling = usize::MAX;
        Some(lifted)
    }

    /// A move up from `held` to `failed` did not arrive and the way back to `held` did, at
    /// `now_ms`. A ceiling below the floor rung (`floor_rung`) stops the moves up too.
    pub fn failed_up(
        &mut self,
        plan: &Plan,
        held: usize,
        failed: usize,
        now_ms: u64,
    ) -> AfterUpFailure {
        self.failed = self.failed.saturating_add(1);
        self.lowered_ms = now_ms;
        self.ceiling = self.ceiling.min(lowered_ceiling(plan, held, failed));
        if self.ceiling < floor_rung(plan.rungs) {
            self.floored = true;
        }
        if self.stopped() {
            AfterUpFailure::Stopped
        } else {
            AfterUpFailure::Lowered(self.ceiling)
        }
    }
}

#[cfg(test)]
#[path = "gp100_app_clock_tests.rs"]
mod tests;
