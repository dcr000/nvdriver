//! GP100 PMU RTOS voltage guard: the pure window over both of the P100's regulators, applied by
//! the always-on guard (`kernel/gp100_guard.rs`) every pass and by the in-line checks, and the
//! restore that puts both back to a `Setting` (which one: `gp100_way_back`).
//!
//! Regulators (report 17 and the measurement on both cards):
//! - the PWM regulator, PTHERM PWM_VID 1 (0x20348 period, 0x2034c duty; 0x20340/0x20344 PWM 0
//!   must not change): V = 0.3 V + 1.0 V x duty / period (Nouveau gk104_volt_get);
//! - the GPIO-VID regulator on seven GPIO lines (VID0..VID6 = lines 0, 1, 2, 6, 7, 10, 27,
//!   registers 0xd610 + 4 x line; envytools PGPIO.GPIO: 4:0 SPECIAL_IDX, 7:6 MODE, 12 OUT, 13 OE,
//!   14 IN, 15 OUT_NEG; Nouveau gf119_gpio_drive/sense). Level of VIDn = OUT ^ OUT_NEG when
//!   OE = 1 and MODE = 0; code = sum(level_n << n); V = 1.2 V - 6.25 mV x code. A lower code is
//!   a higher voltage.
//!
//! A `Window` is a list of watched registers in check order, each with its expected value and
//! rule, plus the GPIO-VID code floor, plus room for more registers (`push`). It lives in zeroed
//! kernel memory and is filled in place (no value of its size is moved): an all-zero `Window` is
//! valid and empty.
use super::gp100_rtos::{Pwm, PWM};
use super::registers::RegisterIo;

/// Most registers one window watches (4 PWM + 7 VID lines + 5 more).
pub const MAX_WATCHED: usize = 16;
/// Most writes of one restore plan.
pub const MAX_WRITES: usize = 2 * MAX_WATCHED;

const DUTY_MASK: u32 = 0x7fff_ffff;

/// The seven GPIO-VID line registers, VID0..VID6 (GPIO lines 0, 1, 2, 6, 7, 10, 27).
pub const VID_LINES: [u32; 7] = [0xd610, 0xd614, 0xd618, 0xd628, 0xd62c, 0xd638, 0xd67c];
/// PGPIO update trigger (Nouveau gf119_gpio_drive sets bit 0 after a line write, commented
/// "update?"). Written only by `restore`, only when the pins do not follow the line registers,
/// and never read.
pub const VID_TRIGGER: u32 = 0xd604;
const LINE_OUT: u32 = 1 << 12;
const LINE_OE: u32 = 1 << 13;
const LINE_IN: u32 = 1 << 14;
const LINE_OUT_NEG: u32 = 1 << 15;
const LINE_MODE: u32 = 3 << 6;
const LINE_SPECIAL: u32 = 0x1f;
/// Line fields that must not change at all: OE, OUT_NEG, MODE, SPECIAL_IDX.
const LINE_CONFIG: u32 = LINE_OE | LINE_OUT_NEG | LINE_MODE | LINE_SPECIAL;
/// Line fields the restore writes (Nouveau gf119_gpio_drive's mask 0x3000, plus the fields the
/// window holds fixed).
pub const LINE_RESTORE: u32 = LINE_CONFIG | LINE_OUT;

/// Absolute PWM duty ceiling whatever the parameters: 112 = 1.0 V at period 160, the table's
/// hot reliability limit.
pub const PWM_DUTY_CEILING: u32 = 112;
/// Absolute GPIO-VID code floor whatever the parameters: 32 = 1.0 V.
pub const VID_CODE_FLOOR: u32 = 32;
/// Default GPIO-VID margin below the snapshot's code: 3 codes = 18.75 mV, the margin the
/// per-card PWM caps give (62 on 0a, 68 on 09: snapshot duty + 3 = +18.75 mV).
pub const VID_MARGIN: u32 = 3;

/// Index of the channel 1 period (0x20348), its duty (0x2034c) and of VID0 in the window's
/// watched list.
const PWM_PERIOD_INDEX: usize = 1;
pub const PWM_DUTY_INDEX: usize = 3;
pub const VID_FIRST: usize = 4;
const VID_END: usize = VID_FIRST + 7;

/// Trip codes (note value); 1 to 5 are `gp100_rtos::Trip::code` for the PWM.
pub mod code {
    pub const PERIOD_0: u32 = 1;
    pub const CHANNEL_0_DUTY: u32 = 2;
    pub const PERIOD_1: u32 = 3;
    pub const DUTY_ROSE: u32 = 4;
    pub const ABOVE_CAP: u32 = 5;
    /// A VID line's OE, OUT_NEG, MODE or SPECIAL_IDX changed.
    pub const VID_LINE: u32 = 6;
    /// The GPIO-VID code is below the floor (voltage above the cap).
    pub const VID_BELOW_FLOOR: u32 = 7;
    /// Controllers-on test mode (`gp100_pmu_ctrl`), from process context only: a regulator
    /// below the held target (the guard's window has no lower bound).
    pub const BELOW_HELD: u32 = 8;
}

/// The value under `mask` must equal the expected value.
pub const RULE_EQUAL: u32 = 0;
/// The value under `mask` must not exceed `limit` (trip `code_above`), nor the expected value
/// (trip `code`). Lower values pass.
pub const RULE_AT_MOST: u32 = 1;

/// One watched register. Plain words so an all-zero entry is valid.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Watched {
    pub register: u32,
    pub expected: u32,
    pub mask: u32,
    pub rule: u32,
    pub limit: u32,
    /// Trip code when the value differs (`RULE_EQUAL`) or rose above the expected value.
    pub code: u32,
    /// `RULE_AT_MOST`: trip code above `limit`.
    pub code_above: u32,
}

impl Watched {
    /// The trip code for this value, if any.
    pub const fn trips(&self, value: u32) -> Option<u32> {
        let now = value & self.mask;
        let expected = self.expected & self.mask;
        if self.rule == RULE_AT_MOST {
            if now > self.limit {
                return Some(self.code_above);
            }
            if now > expected {
                return Some(self.code);
            }
            None
        } else if now != expected {
            Some(self.code)
        } else {
            None
        }
    }
}

/// A trip: the index of the watched register and its code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Breach {
    pub index: usize,
    pub code: u32,
}

/// One restore write: `mask` all ones is a plain write; otherwise read, keep the bits outside
/// `mask`, write.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Write {
    pub register: u32,
    pub mask: u32,
    pub value: u32,
}

/// What both regulators are set to: the PWM channel 1 duty and the GPIO-VID code. One word, so
/// that process context can replace it while the guard's timer callback reads it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Setting(u32);

impl Setting {
    /// Both fit their halves: a window's duty is at most `PWM_DUTY_CEILING`, a code has 7 bits.
    pub const fn new(duty: u32, code: u32) -> Self {
        Self((duty & 0xffff) << 16 | (code & 0x7f))
    }

    pub const fn from_word(word: u32) -> Self {
        Self::new(word >> 16, word)
    }

    pub const fn word(self) -> u32 {
        self.0
    }

    pub const fn duty(self) -> u32 {
        self.0 >> 16
    }

    pub const fn code(self) -> u32 {
        self.0 & 0x7f
    }

    /// The higher voltage of the two on each regulator: the larger duty, the lower code.
    pub const fn higher(self, other: Self) -> Self {
        let (mut duty, mut code) = (self.duty(), self.code());
        if other.duty() > duty {
            duty = other.duty();
        }
        if other.code() < code {
            code = other.code();
        }
        Self::new(duty, code)
    }
}

/// Why `Window::rails` refuses a snapshot (the bring-up then fails before the ACR).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The PWM duty is above the cap.
    PwmAboveCap = 1,
    /// A VID line is not a GPU-driven output in normal mode (OE 0 or MODE not 0).
    VidNotDriven = 2,
    /// The GPIO-VID code is below the floor.
    VidBelowFloor = 3,
}

/// Level of one VID line: OUT ^ OUT_NEG, if the GPU drives it (OE 1, MODE 0).
pub const fn vid_level(line: u32) -> Option<u32> {
    if line & LINE_OE == 0 || line & LINE_MODE != 0 {
        return None;
    }
    Some(((line & LINE_OUT) >> 12) ^ ((line & LINE_OUT_NEG) >> 15))
}

/// The GPIO-VID code of the seven line words (VID0 first), if every line is driven.
pub fn vid_code(lines: &[u32]) -> Option<u32> {
    if lines.len() < 7 {
        return None;
    }
    let mut code = 0;
    for (bit, &line) in lines.iter().take(7).enumerate() {
        code |= vid_level(line)? << bit;
    }
    Some(code)
}

/// GPIO-VID voltage of a code, microvolts: 1.2 V - 6.25 mV x code.
pub const fn vid_microvolts(code: u32) -> u32 {
    1_200_000u32.saturating_sub(6_250 * code)
}

/// PWM voltage, microvolts: 0.3 V + 1.0 V x duty / period (duty bits 11:0).
pub const fn pwm_microvolts(duty: u32, period: u32) -> u32 {
    if period == 0 {
        return u32::MAX;
    }
    300_000 + (1_000_000u64 * (duty & 0xfff) as u64 / period as u64) as u32
}

/// The PWM cap in force: the parameter (0 = the per-card table), never above the ceiling.
pub fn pwm_cap(parameter: u32, table: u32) -> u32 {
    let cap = if parameter == 0 { table } else { parameter };
    cap.min(PWM_DUTY_CEILING)
}

/// The GPIO-VID floor in force: the parameter (0 = snapshot code - `VID_MARGIN`), never below
/// the absolute floor.
pub fn vid_floor(parameter: u32, snapshot_code: u32) -> u32 {
    let floor = if parameter == 0 {
        snapshot_code.saturating_sub(VID_MARGIN)
    } else {
        parameter
    };
    floor.max(VID_CODE_FLOOR)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Window {
    watched: [Watched; MAX_WATCHED],
    count: usize,
    /// The PWM restore writes (Nouveau gk104_volt_set order), the channel 1 duty the snapshot's
    /// (`each_pwm` puts the asked one in).
    pwm: [Write; 4],
    /// 1 when the GPIO-VID regulator is watched (lines at `VID_FIRST..VID_FIRST + 7`).
    vid: u32,
    vid_snapshot: [u32; 7],
    vid_code: u32,
    vid_floor: u32,
    /// The channel 1 duty at the snapshot (`allow_duty_rise` raises the watched value).
    duty: u32,
    /// Restore writes of registers added with `push`, written last.
    extra: [Write; MAX_WATCHED],
    extras: usize,
}

impl Window {
    /// Fills an empty window with both regulators: the four PWM rules of
    /// `gp100_rtos::Pwm::check` (same order and codes) against `pwm` with the channel 1 duty
    /// capped at `pwm_cap`, then each VID line's OE, OUT_NEG, MODE and SPECIAL_IDX held as in
    /// `vid`, then the GPIO-VID code at or above `vid_floor`. Refused (window left empty) when
    /// the snapshot itself is outside these limits.
    pub fn rails(
        &mut self,
        pwm: &Pwm,
        pwm_cap: u32,
        vid: &[u32; 7],
        vid_floor: u32,
    ) -> Result<(), Refusal> {
        let Some(writes) = pwm.restore_writes(pwm_cap) else {
            return Err(Refusal::PwmAboveCap);
        };
        let code = vid_code(vid).ok_or(Refusal::VidNotDriven)?;
        if code < vid_floor {
            return Err(Refusal::VidBelowFloor);
        }
        self.count = 0;
        self.extras = 0;
        let entries = [
            (PWM[0], pwm.0[0], u32::MAX, RULE_EQUAL, code::PERIOD_0, 0),
            (PWM[2], pwm.0[2], u32::MAX, RULE_EQUAL, code::PERIOD_1, 0),
            (
                PWM[1],
                pwm.0[1],
                DUTY_MASK,
                RULE_EQUAL,
                code::CHANNEL_0_DUTY,
                0,
            ),
            (
                PWM[3],
                pwm.0[3],
                DUTY_MASK,
                RULE_AT_MOST,
                code::DUTY_ROSE,
                code::ABOVE_CAP,
            ),
        ];
        for (register, expected, mask, rule, code, code_above) in entries {
            self.watched[self.count] = Watched {
                register,
                expected,
                mask,
                rule,
                limit: pwm_cap,
                code,
                code_above,
            };
            self.count += 1;
        }
        for (index, (register, value)) in writes.into_iter().enumerate() {
            self.pwm[index] = Write {
                register,
                mask: u32::MAX,
                value,
            };
        }
        for (&register, &line) in VID_LINES.iter().zip(vid) {
            self.watched[self.count] = Watched {
                register,
                expected: line,
                mask: LINE_CONFIG,
                rule: RULE_EQUAL,
                limit: 0,
                code: code::VID_LINE,
                code_above: 0,
            };
            self.count += 1;
        }
        self.vid = 1;
        self.vid_snapshot = *vid;
        self.vid_code = code;
        self.vid_floor = vid_floor;
        self.duty = pwm.duty1();
        Ok(())
    }

    /// The trip test (`gp100_pmu_guard_test`): a channel 1 duty cap of `cap`, the restore values
    /// unchanged.
    pub fn set_pwm_cap(&mut self, cap: u32) {
        self.watched[PWM_DUTY_INDEX].limit = cap;
    }

    /// The trip test on the GPIO-VID regulator: a code floor of `floor`, the restore values
    /// unchanged.
    pub fn set_vid_floor(&mut self, floor: u32) {
        self.vid_floor = floor;
    }

    /// Stage 3 step 3.4c: the channel 1 duty may rise `steps` above the snapshot before
    /// `DUTY_ROSE` trips (the cap rule is unchanged, so a rise above the cap still trips first
    /// as `ABOVE_CAP`). `duty_snapshot` and `boot` stay the snapshot's.
    pub fn allow_duty_rise(&mut self, steps: u32) {
        let watched = &mut self.watched[PWM_DUTY_INDEX];
        let duty = (watched.expected & DUTY_MASK).saturating_add(steps) & DUTY_MASK;
        watched.expected = (watched.expected & !DUTY_MASK) | duty;
    }

    /// The channel 1 duty cap in force.
    pub fn pwm_cap(&self) -> u32 {
        self.watched[PWM_DUTY_INDEX].limit
    }

    /// The channel 1 duty of the snapshot (`rails`), whatever rise is allowed since.
    pub fn duty_snapshot(&self) -> u32 {
        self.duty
    }

    pub fn vid_code(&self) -> u32 {
        self.vid_code
    }

    pub fn vid_floor(&self) -> u32 {
        self.vid_floor
    }

    /// The setting of the snapshot (`rails`): the boot voltages.
    pub fn boot(&self) -> Setting {
        Setting::new(self.duty, self.vid_code)
    }

    /// The setting `values` (read in `watched()` order) show, when both regulators are exactly
    /// at `want_uv` (rail 0 GPIO-VID, rail 1 PWM) and nothing in them is a breach: so never
    /// above the window's limits. None otherwise.
    pub fn setting_at(&self, values: &[u32], want_uv: [u32; 2]) -> Option<Setting> {
        if self.vid == 0 || self.check(values).is_some() {
            return None;
        }
        let code = vid_code(values.get(VID_FIRST..VID_END)?)?;
        let duty = values.get(PWM_DUTY_INDEX)? & DUTY_MASK;
        // `check` held the period at the snapshot's.
        let period = self.watched[PWM_PERIOD_INDEX].expected;
        let at = vid_microvolts(code) == want_uv[0] && pwm_microvolts(duty, period) == want_uv[1];
        at.then(|| Setting::new(duty, code))
    }

    /// Adds a watched register and, if given, its restore write (written after both
    /// regulators). False when the window is full (nothing added).
    pub fn push(&mut self, watched: Watched, restore: Option<Write>) -> bool {
        if self.count == MAX_WATCHED || (restore.is_some() && self.extras == MAX_WATCHED) {
            return false;
        }
        self.watched[self.count] = watched;
        self.count += 1;
        if let Some(write) = restore {
            self.extra[self.extras] = write;
            self.extras += 1;
        }
        true
    }

    pub fn watched(&self) -> &[Watched] {
        &self.watched[..self.count]
    }

    /// The first breach among `values` (read in `watched()` order): the per-register rules in
    /// order, then the GPIO-VID code floor.
    pub fn check(&self, values: &[u32]) -> Option<Breach> {
        for (index, (watched, value)) in self.watched().iter().zip(values).enumerate() {
            if let Some(code) = watched.trips(*value) {
                return Some(Breach { index, code });
            }
        }
        if self.vid != 0 {
            let lines = values.get(VID_FIRST..VID_END).unwrap_or(&[]);
            if vid_code(lines).is_none_or(|code| code < self.vid_floor) {
                return Some(Breach {
                    index: VID_FIRST,
                    code: code::VID_BELOW_FLOOR,
                });
            }
        }
        None
    }

    /// The register word of VIDn (`bit`) for `code`: the snapshot's, OUT at the code's level.
    fn line(&self, bit: usize, code: u32) -> u32 {
        let line = self.vid_snapshot[bit];
        let out = ((code >> bit) & 1) ^ ((line & LINE_OUT_NEG) >> 15);
        (line & !LINE_OUT) | (out << 12)
    }

    /// Mask of watched registers not back at `to` (bit n = `watched()[n]`; for a VID line OUT
    /// counts too, and the channel 1 duty is the one of `to`, not the rise `allow_duty_rise`
    /// lets it make), 0 when everything is back.
    pub fn verify(&self, values: &[u32], to: Setting) -> u32 {
        let mut mismatch = 0;
        for (index, (watched, value)) in self.watched().iter().zip(values).enumerate() {
            let (expected, mask) = if self.vid != 0 && (VID_FIRST..VID_END).contains(&index) {
                (
                    self.line(index - VID_FIRST, to.code()),
                    watched.mask | LINE_OUT,
                )
            } else if self.vid != 0 && index == PWM_DUTY_INDEX {
                (to.duty(), watched.mask)
            } else {
                (watched.expected, watched.mask)
            };
            if (value ^ expected) & mask != 0 {
                mismatch |= 1 << index;
            }
        }
        mismatch
    }

    /// Mask of VID lines (bit n = VIDn) whose sensed pin (IN) is not the level of `to`.
    pub fn pins(&self, values: &[u32], to: Setting) -> u32 {
        if self.vid == 0 {
            return 0;
        }
        let mut mismatch = 0;
        for bit in 0..VID_LINES.len() {
            let expected = (to.code() >> bit) & 1;
            let seen = values
                .get(VID_FIRST + bit)
                .map_or(2, |v| (v & LINE_IN) >> 14);
            if seen != expected {
                mismatch |= 1 << bit;
            }
        }
        mismatch
    }

    fn each_vid<F: FnMut(Write)>(&self, code: u32, put: &mut F) {
        if self.vid == 0 {
            return;
        }
        for level in [1, 0] {
            for (bit, &register) in VID_LINES.iter().enumerate() {
                if (code >> bit) & 1 == level {
                    put(Write {
                        register,
                        mask: LINE_RESTORE,
                        value: self.line(bit, code),
                    });
                }
            }
        }
    }

    fn each_pwm<F: FnMut(Write)>(&self, duty: u32, put: &mut F) {
        for &write in &self.pwm {
            if write.register == PWM[3] {
                put(Write {
                    value: (write.value & !DUTY_MASK) | duty,
                    ..write
                });
            } else if write.register != 0 {
                put(write);
            }
        }
    }

    /// The writes that put both regulators back to `to`, in a safe order for the present
    /// readings (`values` in `watched()` order; an unreadable word as 0xffffffff), handed to
    /// `put` one by one (no plan array: the kernel forbids the memset a large zeroed array
    /// costs); returns whether the GPIO-VID regulator goes first. Whatever `to` is, the
    /// registers are the same; everything but the duty and the lines' OUT is the snapshot's.
    ///
    /// Order: the regulator whose voltage must come DOWN goes first. The GPIO-VID one goes first
    /// when its present code is below the one of `to` (or unreadable, or a line not driven);
    /// otherwise the PWM one does. With both too high that is master (GPIO-VID) before slave
    /// (PWM); with both too low the slave rises first; either way the PWM rail does not drop
    /// below the VID rail on the way. Within the GPIO-VID regulator, lines whose level in `to`
    /// is 1 (they can only raise the code: lower the voltage) are written before lines whose
    /// level is 0, so no intermediate code is below the lower of the present code and the one of
    /// `to`. Within the PWM, Nouveau gk104_volt_set order (period, then the duty with the
    /// trigger bit). Registers added with `push` come last.
    pub fn each_restore_write<F>(&self, values: &[u32], to: Setting, mut put: F) -> bool
    where
        F: FnMut(Write),
    {
        let lines = values.get(VID_FIRST..VID_END).unwrap_or(&[]);
        let vid_first = self.vid != 0 && vid_code(lines).is_none_or(|code| code < to.code());
        if vid_first {
            self.each_vid(to.code(), &mut put);
            self.each_pwm(to.duty(), &mut put);
        } else {
            self.each_pwm(to.duty(), &mut put);
            self.each_vid(to.code(), &mut put);
        }
        for &write in &self.extra[..self.extras] {
            put(write);
        }
        vid_first
    }

    /// `each_restore_write` into `out`: how many, and whether the GPIO-VID regulator goes first.
    pub fn restore_plan(
        &self,
        values: &[u32],
        to: Setting,
        out: &mut [Write; MAX_WRITES],
    ) -> (usize, bool) {
        let mut count = 0;
        let vid_first = self.each_restore_write(values, to, |write| {
            if count < MAX_WRITES {
                out[count] = write;
                count += 1;
            }
        });
        (count, vid_first)
    }
}

/// What `restore` did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Restored {
    /// The GPIO-VID regulator was written first.
    pub vid_first: bool,
    /// Bit n: write n of the plan failed (or its read, for a masked write).
    pub failed: u32,
    /// `Window::verify` of the readback (0xffffffff: unreadable).
    pub verify: u32,
    /// `Window::pins` after the line writes, before any trigger.
    pub pins: u32,
    /// `VID_TRIGGER` was written because the pins did not follow.
    pub triggered: bool,
    /// `Window::pins` at the end (after the trigger, if one was written).
    pub pins_after: u32,
}

impl Restored {
    /// Everything back: written, read back equal, pins following.
    pub const fn back(&self) -> bool {
        self.failed == 0 && self.verify == 0 && self.pins_after == 0
    }
}

fn read_all<I: RegisterIo>(io: &mut I, window: &Window, out: &mut [u32; MAX_WATCHED]) -> bool {
    let mut readable = true;
    for (value, watched) in out.iter_mut().zip(window.watched()) {
        *value = match io.read32(watched.register) {
            Ok(word) => word,
            Err(_) => {
                readable = false;
                u32::MAX
            }
        };
    }
    readable
}

/// Puts both regulators back to `to` (`Window::each_restore_write`), reads back and verifies; if
/// the VID pins do not follow the line registers, writes the PGPIO update trigger once (Nouveau
/// gf119_gpio_drive) and reads again. No sleep, no lock: used in the guard's timer callback and
/// in process context. The caller stops the PMU first.
pub fn restore<I: RegisterIo>(io: &mut I, window: &Window, to: Setting) -> Restored {
    let n = window.watched().len();
    let mut values = [0u32; MAX_WATCHED];
    read_all(io, window, &mut values);
    let mut failed = 0u32;
    let mut index = 0;
    let vid_first = window.each_restore_write(&values[..n], to, |write| {
        let value = if write.mask == u32::MAX {
            Ok(write.value)
        } else {
            io.read32(write.register)
                .map(|old| (old & !write.mask) | (write.value & write.mask))
        };
        if value
            .and_then(|value| io.write32(write.register, value))
            .is_err()
            && index < 32
        {
            failed |= 1 << index;
        }
        index += 1;
    });
    let readable = read_all(io, window, &mut values);
    let verify = if readable {
        window.verify(&values[..n], to)
    } else {
        u32::MAX
    };
    let pins = window.pins(&values[..n], to);
    let mut restored = Restored {
        vid_first,
        failed,
        verify,
        pins,
        triggered: false,
        pins_after: pins,
    };
    if pins != 0 {
        restored.triggered = io.write32(VID_TRIGGER, 1).is_ok();
        let readable = read_all(io, window, &mut values);
        restored.pins_after = window.pins(&values[..n], to);
        restored.verify = if readable {
            window.verify(&values[..n], to)
        } else {
            u32::MAX
        };
    }
    restored
}

/// The trip-test cap: one below the snapshot's channel 1 duty, so the unchanged duty is out of
/// window. None when the duty is 0 (no lower cap exists; the test cannot trip).
pub const fn test_cap(duty: u32) -> Option<u32> {
    duty.checked_sub(1)
}

/// The trip-test floor: one above the snapshot's GPIO-VID code. None at code 127.
pub const fn test_floor(code: u32) -> Option<u32> {
    if code >= 127 {
        None
    } else {
        Some(code + 1)
    }
}

/// Latch bits of the guard state, as noted.
pub mod state {
    /// The window tripped: PMU stopped, both regulators put back (`gp100_way_back`), verified.
    pub const TRIPPED: u32 = 1;
    /// The PMU was found halted (CPUCTL bit 4) outside a planned reset.
    pub const HALTED: u32 = 2;
    /// A register read failed (device removed or off the bus): the guard stopped watching.
    pub const LOST: u32 = 4;
    /// Any of these latches the device: nothing more is sent to the PMU.
    pub const LATCHED: u32 = TRIPPED | HALTED | LOST;
}

/// The guard's pace (`gp100_pmu_guard_idle_ms`): the always-on guard's period between passes.
/// The fast period (`FAST_NS`, 1 ms) is the default and the only period whenever anything may
/// move a clock or a rail; the slow period is allowed only while the card sits verified at the
/// plan's idle point with nothing in flight.
pub mod pace {
    /// The fast period (the guard's `PERIOD_NS`).
    pub const FAST_NS: u64 = 1_000_000;
    /// `gp100_pmu_guard_idle_ms` accepted range (ms); anything else is off (0).
    pub const MIN_MS: u32 = 2;
    pub const MAX_MS: u32 = 100;

    /// The parameter as a slow period in ns; `None` when 0 (off) or outside `MIN_MS..=MAX_MS`.
    pub fn slow_ns(parameter_ms: u32) -> Option<u64> {
        (MIN_MS..=MAX_MS)
            .contains(&parameter_ms)
            .then(|| u64::from(parameter_ms) * 1_000_000)
    }

    /// True when the parameter is set but outside the accepted range (one kernel line).
    pub fn rejected(parameter_ms: u32) -> bool {
        parameter_ms != 0 && slow_ns(parameter_ms).is_none()
    }

    /// The period of the next pass (ns). The slow period only when the parameter is valid, the
    /// card is at the plan's idle point with the idle move's read-backs verified (`at_idle`),
    /// no host request that can move a clock or a rail is in flight or about to be sent
    /// (`request_pending`), no state bit is set (any bit, not only the latched ones: an unknown
    /// bit is treated as unclean) and no trip test is pending (`test_pending`). Otherwise
    /// `FAST_NS`.
    pub fn period_ns(
        parameter_ms: u32,
        at_idle: bool,
        request_pending: bool,
        bits: u32,
        test_pending: bool,
    ) -> u64 {
        let clean = bits == 0;
        match slow_ns(parameter_ms) {
            Some(slow) if at_idle && !request_pending && clean && !test_pending => slow,
            _ => FAST_NS,
        }
    }
}

/// PMU CPUCTL halted bit (Nouveau nvkm_falcon_v1_wait_for_halt tests 0x100 bit 4).
pub const CPUCTL_HALTED: u32 = 0x10;

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use nv_rs_abi::NvStatus;
    use std::{collections::BTreeMap, vec::Vec};

    const TRIGGER: u32 = 0x8000_0000;
    /// Card 09 after our cold DEVINIT: code 79 = 706.25 mV, duty 0x41 / 0xa0 = 706.25 mV.
    const LINES_09: [u32; 7] = [0x7000, 0x7000, 0x7000, 0x7000, 0x2000, 0x2000, 0x7000];
    const PWM_09: Pwm = Pwm([0xa0, 0x50, 0xa0, 0x41]);
    /// Card 0a: code 85 = 668.75 mV, duty 0x3b = 668.75 mV.
    const LINES_0A: [u32; 7] = [0x7000, 0x2000, 0x7000, 0x2000, 0x7000, 0x2000, 0x7000];
    const PWM_0A: Pwm = Pwm([0xa0, 0x50, 0xa0, 0x3b]);

    /// Readings in the window's check order: PWM 0x20340, 0x20348, 0x20344, 0x2034c, then the
    /// seven lines.
    fn ordered(pwm: &Pwm, lines: &[u32; 7]) -> Vec<u32> {
        let mut values = std::vec![pwm.0[0], pwm.0[2], pwm.0[1], pwm.0[3]];
        values.extend_from_slice(lines);
        values
    }

    fn window_0a() -> Window {
        let mut window = Window::default();
        window.rails(&PWM_0A, 62, &LINES_0A, 82).unwrap();
        window
    }

    /// Lines with the given code (OUT only, OE 1, IN following).
    fn lines_for(code: u32) -> [u32; 7] {
        let mut lines = [0; 7];
        for (bit, line) in lines.iter_mut().enumerate() {
            *line = if (code >> bit) & 1 == 1 {
                0x7000
            } else {
                0x2000
            };
        }
        lines
    }

    #[test]
    fn measured_patterns_decode_to_the_measured_voltages() {
        assert_eq!(vid_code(&LINES_09), Some(79));
        assert_eq!(vid_microvolts(79), 706_250);
        assert_eq!(pwm_microvolts(PWM_09.duty1(), PWM_09.0[2]), 706_250);
        assert_eq!(vid_code(&LINES_0A), Some(85));
        assert_eq!(vid_microvolts(85), 668_750);
        assert_eq!(pwm_microvolts(PWM_0A.duty1(), PWM_0A.0[2]), 668_750);
        assert_eq!(vid_microvolts(0), 1_200_000);
        assert_eq!(vid_microvolts(VID_CODE_FLOOR), 1_000_000);
        assert_eq!(pwm_microvolts(PWM_DUTY_CEILING, 160), 1_000_000);
        // OUT_NEG inverts; OE 0 or a special mode is not a driven line.
        assert_eq!(vid_level(0xa000), Some(1));
        assert_eq!(vid_level(0xb000), Some(0));
        assert_eq!(vid_level(0x1000), None);
        assert_eq!(vid_level(0x3040), None);
        assert_eq!(vid_code(&LINES_0A[..6]), None);
        assert_eq!(lines_for(85), LINES_0A);
        assert_eq!(lines_for(79), LINES_09);
    }

    #[test]
    fn one_duty_step_allowed_exactly() {
        // Step 3.4c on card 0a: snapshot duty 0x3b, tightened cap 0x3c, one rise allowed.
        let mut window = window_0a();
        window.set_pwm_cap(0x3c);
        let at = |duty: u32| ordered(&Pwm([0xa0, 0x50, 0xa0, duty]), &LINES_0A);
        assert_eq!(
            window.check(&at(0x3c)).map(|b| b.code),
            Some(code::DUTY_ROSE)
        );
        window.allow_duty_rise(1);
        assert_eq!(window.pwm_cap(), 0x3c);
        assert_eq!(window.check(&at(0x3b)), None);
        assert_eq!(window.check(&at(0x3c)), None);
        assert_eq!(window.check(&at(0x3c | TRIGGER)), None);
        assert_eq!(
            window.check(&at(0x3d)).map(|b| b.code),
            Some(code::ABOVE_CAP)
        );
        // The restore still writes the snapshot duty.
        let mut plan = [Write::default(); MAX_WRITES];
        let (count, _) = window.restore_plan(&at(0x3c), window.boot(), &mut plan);
        assert!(plan[..count]
            .iter()
            .any(|write| write.register == PWM[3] && write.value & DUTY_MASK == 0x3b));
    }

    /// The rise is for `check` only: back to the snapshot means the snapshot's duty.
    #[test]
    fn an_allowed_rise_does_not_change_what_back_to_the_snapshot_means() {
        let mut window = window_0a();
        window.allow_duty_rise(62 - 0x3b);
        let boot = window.boot();
        let at = |duty: u32| ordered(&Pwm([0xa0, 0x50, 0xa0, duty]), &LINES_0A);
        for duty in 0x3b..=62 {
            assert_eq!(window.check(&at(duty)), None);
            let expected = u32::from(duty != 0x3b) << PWM_DUTY_INDEX;
            for word in [duty, duty | TRIGGER] {
                assert_eq!(window.verify(&at(word), boot), expected, "{word:x}");
            }
        }
        assert_eq!(window.duty_snapshot(), 0x3b);
        // A restore from the raised duty is seen as complete.
        let mut board = Board::new(&Pwm([0xa0, 0x50, 0xa0, 62]), &LINES_0A, false);
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.back(), "{restored:?}");
        assert_eq!(board.registers[&PWM[3]], TRIGGER | 0x3b);
        // The trip test's cap is below the snapshot's duty, so the unchanged duty trips it.
        window.set_pwm_cap(test_cap(window.duty_snapshot()).unwrap());
        assert_eq!(
            window.check(&at(0x3b)).map(|b| b.code),
            Some(code::ABOVE_CAP)
        );
    }

    #[test]
    fn caps_and_floors_follow_the_parameters_within_the_absolute_limits() {
        assert_eq!(pwm_cap(0, 62), 62);
        assert_eq!(pwm_cap(79, 62), 79);
        assert_eq!(pwm_cap(200, 62), PWM_DUTY_CEILING);
        assert_eq!(vid_floor(0, 85), 82);
        assert_eq!(vid_floor(0, 79), 76);
        assert_eq!(vid_floor(70, 85), 70);
        assert_eq!(vid_floor(5, 85), VID_CODE_FLOOR);
        assert_eq!(vid_floor(0, 20), VID_CODE_FLOOR);
        assert_eq!(test_floor(85), Some(86));
        assert_eq!(test_floor(127), None);
        assert_eq!(test_cap(PWM_0A.duty1()), Some(0x3a));
        assert_eq!(test_cap(0), None);
    }

    #[test]
    fn pwm_rules_match_the_in_wait_watchdog() {
        let window = window_0a();
        let samples = [
            0u32,
            0x50,
            0x51,
            0x9f,
            0xa0,
            0xa1,
            0x360,
            0x3a,
            0x3b,
            62,
            63,
            0x7fff_ffff,
        ];
        let mut cases = 0;
        for a in samples {
            for b in samples {
                for c in samples {
                    for d in samples {
                        for trigger in [0, TRIGGER] {
                            let now = Pwm([a, b | trigger, c, d | trigger]);
                            let expected = PWM_0A.check(&now, 62).err().map(|trip| trip.code());
                            let got = window.check(&ordered(&now, &LINES_0A)).map(|b| b.code);
                            assert_eq!(got, expected, "{now:x?}");
                            cases += 1;
                        }
                    }
                }
            }
        }
        assert!(cases > 40_000);
    }

    #[test]
    fn vid_rules_hold_the_line_config_and_the_floor() {
        let window = window_0a();
        assert_eq!(window.vid_code(), 85);
        assert_eq!(window.vid_floor(), 82);
        assert_eq!(window.watched().len(), 11);
        let at = |lines: &[u32; 7]| window.check(&ordered(&PWM_0A, lines));
        assert_eq!(at(&LINES_0A), None);
        // Higher codes (lower voltage) pass; down to the floor passes; below trips.
        assert_eq!(at(&lines_for(127)), None);
        assert_eq!(at(&lines_for(82)), None);
        let below = Some(Breach {
            index: VID_FIRST,
            code: code::VID_BELOW_FLOOR,
        });
        assert_eq!(at(&lines_for(81)), below);
        assert_eq!(at(&lines_for(0)), below);
        // OE dropped, OUT_NEG flipped, a mode or special index set: the line trips.
        for (bit, changed) in [(0, 0x5000), (1, 0xa000), (6, 0x7040), (3, 0x2001)] {
            let mut lines = LINES_0A;
            lines[bit] = changed;
            assert_eq!(
                at(&lines),
                Some(Breach {
                    index: VID_FIRST + bit,
                    code: code::VID_LINE
                }),
                "{bit} {changed:x}"
            );
        }
        // IN alone is not a change.
        let mut lines = LINES_0A;
        lines[1] |= LINE_IN;
        assert_eq!(at(&lines), None);
        // A short reading is a breach, not a pass.
        assert_eq!(window.check(&ordered(&PWM_0A, &LINES_0A)[..8]), below);
    }

    #[test]
    fn snapshots_outside_the_limits_are_refused() {
        let mut window = Window::default();
        let above = Pwm([0xa0, 0x50, 0xa0, 63]);
        assert_eq!(
            window.rails(&above, 62, &LINES_0A, 82),
            Err(Refusal::PwmAboveCap)
        );
        let mut floating = LINES_0A;
        floating[2] = 0x1000;
        assert_eq!(
            window.rails(&PWM_0A, 62, &floating, 82),
            Err(Refusal::VidNotDriven)
        );
        assert_eq!(
            window.rails(&PWM_0A, 62, &LINES_0A, 86),
            Err(Refusal::VidBelowFloor)
        );
        assert_eq!(window, Window::default());
    }

    #[test]
    fn the_trip_test_windows_trip_the_unchanged_readings() {
        let reading = ordered(&PWM_0A, &LINES_0A);
        let mut pwm = window_0a();
        pwm.set_pwm_cap(test_cap(pwm.duty_snapshot()).unwrap());
        assert_eq!(
            pwm.check(&reading),
            Some(Breach {
                index: PWM_DUTY_INDEX,
                code: code::ABOVE_CAP
            })
        );
        let mut vid = window_0a();
        vid.set_vid_floor(test_floor(85).unwrap());
        assert_eq!(
            vid.check(&reading),
            Some(Breach {
                index: VID_FIRST,
                code: code::VID_BELOW_FLOOR
            })
        );
        let mut plain = [Write::default(); MAX_WRITES];
        let mut tested = plain;
        let normal = window_0a().restore_plan(&reading, vid.boot(), &mut plain);
        assert_eq!(vid.restore_plan(&reading, vid.boot(), &mut tested), normal);
        assert_eq!(plain, tested);
    }

    #[test]
    fn verify_and_pins_mask_what_is_not_back() {
        let window = window_0a();
        let mut reading = ordered(&PWM_0A, &LINES_0A);
        let boot = window.boot();
        assert_eq!(window.verify(&reading, boot), 0);
        assert_eq!(window.pins(&reading, boot), 0);
        reading[3] = 0x3a;
        reading[VID_FIRST + 1] = 0x3000; // OUT set in the register, pin still low
        let wrong = (1 << 3) | (1 << (VID_FIRST + 1));
        assert_eq!(window.verify(&reading, boot), wrong);
        assert_eq!(window.pins(&reading, boot), 0);
        reading[VID_FIRST + 1] = 0x6000; // register back, pin high
        assert_eq!(window.pins(&reading, boot), 0b10);
        assert_eq!(
            window
                .watched()
                .iter()
                .map(|w| w.register)
                .collect::<Vec<_>>(),
            [
                0x20340, 0x20348, 0x20344, 0x2034c, 0xd610, 0xd614, 0xd618, 0xd628, 0xd62c, 0xd638,
                0xd67c
            ]
        );
    }

    /// Register file whose pins follow OUT ^ OUT_NEG at once (or only after the trigger), with
    /// a write log and the lowest VID code seen after any write.
    struct Board {
        registers: BTreeMap<u32, u32>,
        latch_on_trigger: bool,
        log: Vec<(u32, u32)>,
        lowest: u32,
    }

    fn follow(line: u32) -> u32 {
        let level = vid_level(line).unwrap_or(0);
        (line & !LINE_IN) | (level << 14)
    }

    impl Board {
        fn new(pwm: &Pwm, lines: &[u32; 7], latch_on_trigger: bool) -> Self {
            let mut registers = BTreeMap::new();
            for (register, value) in PWM.iter().zip(pwm.0) {
                registers.insert(*register, value);
            }
            for (register, value) in VID_LINES.iter().zip(lines) {
                registers.insert(*register, follow(*value));
            }
            let mut board = Self {
                registers,
                latch_on_trigger,
                log: Vec::new(),
                lowest: 0,
            };
            board.lowest = board.code();
            board
        }

        /// The code the output registers select.
        fn code(&self) -> u32 {
            let lines: Vec<u32> = VID_LINES.iter().map(|r| self.registers[r]).collect();
            vid_code(&lines).unwrap_or(0)
        }
    }

    impl RegisterIo for Board {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            assert_ne!(offset, VID_TRIGGER, "the trigger is never read");
            self.registers.get(&offset).copied().ok_or(NvStatus(0xffff))
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.log.push((offset, value));
            if offset == VID_TRIGGER {
                for register in VID_LINES {
                    let line = self.registers[&register];
                    self.registers.insert(register, follow(line));
                }
                return Ok(());
            }
            let value = if !VID_LINES.contains(&offset) {
                value
            } else if self.latch_on_trigger {
                // The pin keeps its old level until the trigger.
                (value & !LINE_IN) | (self.registers[&offset] & LINE_IN)
            } else {
                follow(value)
            };
            self.registers.insert(offset, value);
            self.lowest = self.lowest.min(self.code());
            Ok(())
        }
    }

    #[test]
    fn restore_of_unchanged_rails_writes_the_same_values_and_no_trigger() {
        let window = window_0a();
        let mut board = Board::new(&PWM_0A, &LINES_0A, false);
        let before = board.registers.clone();
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.back(), "{restored:?}");
        assert!(!restored.vid_first && !restored.triggered);
        assert_eq!(board.log.len(), 11);
        assert!(board
            .log
            .iter()
            .all(|&(register, _)| register != VID_TRIGGER));
        // PWM in volt_set order with the trigger bit on the duties, then the lines.
        assert_eq!(
            &board.log[..4],
            &[
                (0x20340, 0xa0),
                (0x20344, TRIGGER | 0x50),
                (0x20348, 0xa0),
                (0x2034c, TRIGGER | 0x3b)
            ]
        );
        for &(register, value) in &board.log[4..] {
            let bit = VID_LINES.iter().position(|&r| r == register).unwrap();
            assert_eq!(value, LINES_0A[bit]);
        }
        // The lines (level-1 lines first) and the PWM words end as they began.
        for register in VID_LINES {
            assert_eq!(board.registers[&register], before[&register]);
        }
        assert_eq!(board.lowest, 85);
    }

    #[test]
    fn a_setting_is_one_word_and_the_higher_one_is_taken_rail_by_rail() {
        let boot = window_0a().boot();
        assert_eq!((boot.duty(), boot.code()), (0x3b, 85));
        assert_eq!(Setting::from_word(boot.word()), boot);
        assert_eq!(Setting::default().word(), 0);
        for duty in 0..=PWM_DUTY_CEILING {
            for code in 0..=127 {
                let setting = Setting::new(duty, code);
                assert_eq!((setting.duty(), setting.code()), (duty, code));
                assert_eq!(Setting::from_word(setting.word()), setting);
                let higher = setting.higher(boot);
                assert_eq!(higher, boot.higher(setting));
                assert_eq!(higher.duty(), duty.max(0x3b));
                assert_eq!(higher.code(), code.min(85));
            }
        }
    }

    /// Only both regulators at exactly the voltages asked for, inside the window, are a setting.
    #[test]
    fn a_setting_is_read_back_only_at_the_wanted_voltages_and_without_a_breach() {
        let mut window = window_0a();
        let at = |duty: u32, code: u32| ordered(&Pwm([0xa0, 0x50, 0xa0, duty]), &lines_for(code));
        let boot = window.boot();
        let boot_uv = [668_750, 668_750];
        assert_eq!(window.setting_at(&at(0x3b, 85), boot_uv), Some(boot));
        let raised = [681_250, 687_500];
        // The rise is not allowed yet: a breach is never a setting.
        assert_eq!(window.setting_at(&at(62, 83), raised), None);
        window.allow_duty_rise(62 - 0x3b);
        let read = window.setting_at(&at(62 | TRIGGER, 83), raised);
        assert_eq!(read, Some(Setting::new(62, 83)));
        // One regulator still on its way, or past the target.
        for (duty, code) in [(61, 83), (62, 84), (0x3b, 83), (62, 85), (62, 82), (60, 82)] {
            assert_eq!(window.setting_at(&at(duty, code), raised), None);
        }
        // Outside the window whatever is asked for; a changed period; a short reading.
        assert_eq!(window.setting_at(&at(63, 83), [681_250, 693_750]), None);
        assert_eq!(window.setting_at(&at(62, 81), [693_750, 687_500]), None);
        let mut period = at(62, 83);
        period[1] = 0xa1;
        assert_eq!(window.setting_at(&period, raised), None);
        assert_eq!(window.setting_at(&at(62, 83)[..10], raised), None);
        assert_eq!(Window::default().setting_at(&at(62, 83), raised), None);
    }

    /// `restore` to any setting: the same eleven registers as to the boot voltages, only the
    /// duty and the lines' OUT differ, inverted lines included.
    #[test]
    fn restore_goes_to_the_setting_asked_for_with_the_same_registers() {
        let mut inverted = LINES_0A;
        inverted[0] ^= LINE_OUT | LINE_OUT_NEG;
        inverted[1] ^= LINE_OUT | LINE_OUT_NEG;
        for lines in [LINES_0A, inverted] {
            let mut window = Window::default();
            window.rails(&PWM_0A, 80, &lines, 64).unwrap();
            window.allow_duty_rise(80 - 0x3b);
            for (duty, code) in [(80, 64), (74, 70), (0x3b, 85), (63, 81), (80, 127)] {
                let to = Setting::new(duty, code);
                for start in [64, 85, 70, 0, 127] {
                    let mut board = Board::new(&PWM_0A, &lines, false);
                    for (bit, register) in VID_LINES.into_iter().enumerate() {
                        let line = window.line(bit, start);
                        board.registers.insert(register, follow(line));
                    }
                    board.lowest = start;
                    let restored = restore(&mut board, &window, to);
                    assert!(restored.back(), "{restored:?}");
                    assert_eq!(restored.vid_first, start < code);
                    assert_eq!(board.code(), code);
                    // No higher voltage on the way.
                    assert_eq!(board.lowest, start.min(code));
                    assert_eq!(board.registers[&PWM[3]], TRIGGER | duty);
                    assert_eq!(board.registers[&PWM[2]], 0xa0);
                    assert_eq!(board.registers[&PWM[1]], TRIGGER | 0x50);
                    let mut written: Vec<u32> = board.log.iter().map(|w| w.0).collect();
                    written.sort_unstable();
                    let mut all: Vec<u32> = PWM.into_iter().chain(VID_LINES).collect();
                    all.sort_unstable();
                    assert_eq!(written, all);
                    for (register, line) in VID_LINES.into_iter().zip(lines) {
                        let kept = board.registers[&register] ^ line;
                        assert_eq!(kept & !(LINE_OUT | LINE_IN), 0);
                    }
                }
            }
        }
    }

    #[test]
    fn a_raised_vid_rail_comes_down_first_and_never_through_a_lower_code() {
        let window = window_0a();
        for start in [64, 40, 0, 84, 21] {
            let mut board = Board::new(&PWM_0A, &lines_for(start), false);
            let restored = restore(&mut board, &window, window.boot());
            assert!(
                restored.back() && restored.vid_first,
                "{start} {restored:?}"
            );
            assert_eq!(board.code(), 85);
            assert_eq!(board.lowest, start, "never below where it was");
            assert!(VID_LINES.contains(&board.log[0].0));
            assert_eq!(board.log[7].0, 0x20340);
        }
    }

    #[test]
    fn a_raised_pwm_rail_comes_down_first() {
        let window = window_0a();
        let mut board = Board::new(&Pwm([0xa0, 0x50, 0xa0, 0x50]), &LINES_0A, false);
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.back() && !restored.vid_first);
        assert_eq!(board.log[0].0, 0x20340);
        assert_eq!(board.log[3], (0x2034c, TRIGGER | 0x3b));
        // Both high: master (VID) first.
        let mut board = Board::new(&Pwm([0xa0, 0x50, 0xa0, 0x50]), &lines_for(40), false);
        assert!(restore(&mut board, &window, window.boot()).vid_first);
        // Both low: the PWM (slave) rises first, the VID never goes below the snapshot.
        let mut board = Board::new(&Pwm([0xa0, 0x50, 0xa0, 0x30]), &lines_for(100), false);
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.back() && !restored.vid_first);
        assert_eq!(board.lowest, 85);
        // A line no longer driven: VID first, and the line is an output again.
        let mut lines = LINES_0A;
        lines[0] = 0x1000;
        let mut board = Board::new(&PWM_0A, &lines, false);
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.back() && restored.vid_first, "{restored:?}");
        assert_eq!(board.registers[&0xd610] & 0xb0df, 0x3000);
    }

    #[test]
    fn pins_that_wait_for_the_update_trigger_get_it_once() {
        let window = window_0a();
        let mut board = Board::new(&PWM_0A, &lines_for(70), true);
        let restored = restore(&mut board, &window, window.boot());
        assert!(restored.triggered && restored.pins != 0, "{restored:?}");
        assert!(restored.back(), "{restored:?}");
        assert_eq!(board.log.iter().filter(|w| w.0 == VID_TRIGGER).count(), 1);
        assert_eq!(board.log.last(), Some(&(VID_TRIGGER, 1)));
    }

    #[test]
    fn more_registers_can_be_watched_and_restored() {
        let mut window = window_0a();
        let extra = Watched {
            register: 0xe100,
            expected: 0x4,
            mask: 0x7,
            rule: RULE_EQUAL,
            limit: 0,
            code: 0x10,
            code_above: 0,
        };
        let write = Write {
            register: 0xe100,
            mask: u32::MAX,
            value: 0x4,
        };
        assert!(window.push(extra, Some(write)));
        let mut values = ordered(&PWM_0A, &LINES_0A);
        values.push(0x4);
        assert_eq!(window.check(&values), None);
        values[11] = 0x5;
        assert_eq!(
            window.check(&values),
            Some(Breach {
                index: 11,
                code: 0x10
            })
        );
        let mut plan = [Write::default(); MAX_WRITES];
        let (count, _) = window.restore_plan(&values, window.boot(), &mut plan);
        assert_eq!(count, 12);
        assert_eq!(plan[11], write);
        for _ in 12..MAX_WATCHED {
            assert!(window.push(extra, None));
        }
        assert!(!window.push(extra, None));
        assert_eq!(Window::default().check(&[1, 2, 3]), None);
    }

    #[test]
    fn pace_parameter_zero_is_always_fast() {
        for at_idle in [false, true] {
            for pending in [false, true] {
                for bits in [0, state::TRIPPED, state::HALTED, state::LOST, 8] {
                    for test in [false, true] {
                        assert_eq!(
                            pace::period_ns(0, at_idle, pending, bits, test),
                            pace::FAST_NS
                        );
                    }
                }
            }
        }
        assert_eq!(pace::FAST_NS, 1_000_000);
    }

    #[test]
    fn pace_slow_only_when_everything_holds() {
        assert_eq!(pace::period_ns(10, true, false, 0, false), 10_000_000);
        assert_eq!(pace::period_ns(2, true, false, 0, false), 2_000_000);
        assert_eq!(pace::period_ns(100, true, false, 0, false), 100_000_000);
    }

    #[test]
    fn pace_each_input_forces_fast() {
        let fast = pace::FAST_NS;
        assert_eq!(
            pace::period_ns(10, false, false, 0, false),
            fast,
            "not at idle"
        );
        assert_eq!(
            pace::period_ns(10, true, true, 0, false),
            fast,
            "request pending"
        );
        assert_eq!(
            pace::period_ns(10, true, false, state::TRIPPED, false),
            fast
        );
        assert_eq!(pace::period_ns(10, true, false, state::HALTED, false), fast);
        assert_eq!(pace::period_ns(10, true, false, state::LOST, false), fast);
        assert_eq!(
            pace::period_ns(10, true, false, state::LATCHED, false),
            fast
        );
        assert_eq!(
            pace::period_ns(10, true, false, 8, false),
            fast,
            "unknown bit"
        );
        assert_eq!(
            pace::period_ns(10, true, false, 0, true),
            fast,
            "trip test pending"
        );
    }

    #[test]
    fn pace_parameter_outside_range_is_off() {
        for ms in [1, 101, 1000, u32::MAX] {
            assert_eq!(pace::slow_ns(ms), None);
            assert!(pace::rejected(ms));
            assert_eq!(pace::period_ns(ms, true, false, 0, false), pace::FAST_NS);
        }
        assert!(!pace::rejected(0));
        assert!(!pace::rejected(2));
        assert!(!pace::rejected(100));
        assert_eq!(pace::slow_ns(0), None);
    }
}
