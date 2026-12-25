//! A model of the card and of the driver's moves (`kernel/gp100_pmu.rs`): after every single
//! register write of the firmware and every step of the driver, every way a cycle can end is
//! tried on a copy, and the voltage left behind is compared with the clock left running.
extern crate std;
use super::*;
use crate::gpu::{
    gp100_guard::{
        pwm_microvolts, restore, vid_code, vid_level, vid_microvolts, VID_LINES, VID_TRIGGER,
    },
    gp100_ladder::{check_move_with, plan, plan_window, Plan, PlanTop},
    gp100_operating_point::{
        order, triplet, window_caps, Order, Rail, CLK_UNIT, RAILS, STEP_UV, VOLT_SET,
    },
    gp100_rtos::{Pwm, PWM},
    registers::RegisterIo,
};
use nv_rs_abi::NvStatus;
use std::{collections::BTreeMap, vec::Vec};

const LINE_IN: u32 = 1 << 14;
const PERIOD: u32 = 0xa0;

/// How a cycle ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    /// The guard's timer callback: restore, then once more from process context (`check`).
    Callback,
    /// A check in process context (`trip`), `ctrl_low` too.
    InLine,
    /// The guard could not read the card (`lost`), or a step failed without a trip: the PMU is
    /// reset, nothing is restored before `finish`.
    NoRestore,
}

const ENDS: [End; 3] = [End::Callback, End::InLine, End::NoRestore];

/// What is wrong with the regulators when it happens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    /// Nothing: a halt of the firmware, the trip test.
    None,
    DutyTooHigh,
    DutyTooLow,
    CodeTooLow,
    CodeTooHigh,
    LineNotDriven,
    PeriodChanged,
}

const FAULTS: [Fault; 7] = [
    Fault::None,
    Fault::DutyTooHigh,
    Fault::DutyTooLow,
    Fault::CodeTooLow,
    Fault::CodeTooHigh,
    Fault::LineNotDriven,
    Fault::PeriodChanged,
];

/// Every ending of one step, and the ones that left too little voltage.
#[derive(Clone, Default)]
struct Seen {
    tried: usize,
    short: Vec<(&'static str, End, Fault)>,
}

#[derive(Clone)]
struct Model {
    plan: Plan,
    window: Window,
    registers: BTreeMap<u32, u32>,
    boot_uv: [u32; RAILS],
    /// The highest GPC clock that may run now.
    clock: u32,
    /// The highest voltages the driver read back so far.
    highest: [u32; RAILS],
    /// The guard's copy of the setting, and the driver's.
    guard: Setting,
    way: WayBack,
    at: Point,
    /// The rule before this module: always the boot setting.
    old_rule: bool,
    path: &'static str,
    seen: Seen,
}

impl RegisterIo for Model {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.registers.get(&offset).copied().ok_or(NvStatus(0xffff))
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        assert_ne!(offset, VID_TRIGGER, "the pins follow in this model");
        assert!(self.registers.contains_key(&offset), "{offset:x} written");
        let mut now = value;
        if VID_LINES.contains(&offset) {
            now = (value & !LINE_IN) | vid_level(value).unwrap_or(0) << 14;
        }
        self.registers.insert(offset, now);
        Ok(())
    }
}

fn line(code: u32, bit: usize) -> u32 {
    if (code >> bit) & 1 == 1 {
        0x7000
    } else {
        0x2000
    }
}

fn duty_of(uv: u32) -> u32 {
    (uv - 300_000) * PERIOD / 1_000_000
}

fn code_of(uv: u32) -> u32 {
    (1_200_000 - uv) / STEP_UV
}

impl Model {
    /// The card at `bus` as the driver finds it: both regulators at the boot voltage.
    fn cold(bus: u8) -> Self {
        let boot = if bus == 0x0a { 668_750 } else { 706_250 };
        let mut registers = BTreeMap::new();
        let duty = 0x8000_0000 | duty_of(boot);
        for (register, value) in PWM.into_iter().zip([PERIOD, 0x50, PERIOD, duty]) {
            registers.insert(register, value);
        }
        for (bit, register) in VID_LINES.into_iter().enumerate() {
            registers.insert(register, line(code_of(boot), bit));
        }
        Self::load(bus, registers, [boot; RAILS], 499_600)
    }

    /// `arm`: the snapshot, the plan's window, no clock request sent.
    fn load(bus: u8, registers: BTreeMap<u32, u32>, boot_uv: [u32; RAILS], clock: u32) -> Self {
        let plan = plan(0, bus, 0, 0, PlanTop::Stock).unwrap();
        let pwm = Pwm(PWM.map(|register| registers[&register]));
        let lines = VID_LINES.map(|register| registers[&register]);
        let now = [
            vid_microvolts(vid_code(&lines).unwrap()),
            pwm_microvolts(pwm.duty1(), PERIOD),
        ];
        let (cap, floor) = plan_window(&plan, now, PERIOD, 0, 0);
        let mut window = Window::default();
        window.rails(&pwm, cap, &lines, floor).unwrap();
        window.allow_duty_rise(cap - pwm.duty1());
        let at = Point {
            rails: now.map(|uv| Rail {
                target_uv: uv,
                floor_uv: uv,
            }),
            clocks: [clock, 1_544_000, 1_544_000, 1_670_000],
        };
        Self {
            plan,
            window,
            registers,
            boot_uv,
            clock,
            highest: now,
            guard: window.boot(),
            way: WayBack::new(window.boot()),
            at,
            old_rule: false,
            path: "load",
            seen: Seen::default(),
        }
    }

    fn values(&self) -> Vec<u32> {
        let watched = self.window.watched().iter();
        watched.map(|w| self.registers[&w.register]).collect()
    }

    fn uv(&self) -> [u32; RAILS] {
        let lines = VID_LINES.map(|register| self.registers[&register]);
        [
            vid_code(&lines).map_or(0, vid_microvolts),
            pwm_microvolts(self.registers[&PWM[3]] & 0xfff, self.registers[&PWM[2]]),
        ]
    }

    /// NVIDIA's own voltage for the highest clock that may run.
    fn needed(&self) -> [u32; RAILS] {
        if self.clock <= FFR_LIMIT_KHZ {
            return self.boot_uv;
        }
        let mut rungs = self.plan.rungs.iter();
        let at = rungs.rfind(|rung| rung.clocks[0] <= self.clock);
        at.unwrap().stock_uv
    }

    /// Enough for the clock, and nothing above what was read back in this cycle.
    fn covered(&self) -> bool {
        let (now, needed) = (self.uv(), self.needed());
        let most = self.highest.map(|uv| uv.min(self.plan.outer_uv));
        let within = now[0] <= most[0] && now[1] <= most[1];
        assert!(within, "{} {now:?}", self.path);
        now[0] >= needed[0] && now[1] >= needed[1]
    }

    /// The rule under test: `to`, or with `old_rule` always the boot setting.
    fn rule(&self, to: Setting) -> Setting {
        if self.old_rule {
            return self.window.boot();
        }
        to
    }

    fn put_back(&mut self, to: Setting) -> bool {
        let (to, window) = (self.rule(to), self.window);
        let restored = restore(self, &window, to);
        assert!(restored.back(), "{restored:?}");
        self.covered()
    }

    /// `finish`.
    fn finish(&mut self) -> bool {
        let to = self.rule(self.way.at_end(self.window.boot()));
        let values = self.values();
        if self.window.verify(&values, to) == 0 && self.window.pins(&values, to) == 0 {
            return self.covered();
        }
        self.put_back(to)
    }

    fn fault(&mut self, fault: Fault) {
        let duty = self.registers[&PWM[3]];
        let code = vid_code(&VID_LINES.map(|r| self.registers[&r])).unwrap();
        let wrong = match fault {
            Fault::None => return,
            Fault::CodeTooLow => return self.set_code(code.saturating_sub(20)),
            Fault::CodeTooHigh => return self.set_code((code + 20).min(127)),
            Fault::DutyTooHigh => (PWM[3], duty + 20),
            Fault::DutyTooLow => (PWM[3], duty - 20),
            Fault::LineNotDriven => (VID_LINES[3], 0),
            Fault::PeriodChanged => (PWM[2], 0x360),
        };
        self.registers.insert(wrong.0, wrong.1);
    }

    fn set_code(&mut self, code: u32) {
        for (bit, register) in VID_LINES.into_iter().enumerate() {
            self.registers.insert(register, line(code, bit));
        }
    }

    /// Ends a copy of the cycle here, in every way, and notes the ones that fell short.
    fn step(&mut self) {
        for end in ENDS {
            for fault in FAULTS {
                let mut copy = self.clone();
                copy.fault(fault);
                let (guard, way) = (copy.guard, copy.way.setting());
                let trip = match end {
                    // The process copy may be one step behind the guard's: both must do.
                    End::Callback => copy.put_back(guard) & copy.put_back(way),
                    End::InLine => copy.put_back(way),
                    End::NoRestore => true,
                };
                self.seen.tried += 1;
                if !(trip & copy.finish()) {
                    self.seen.short.push((self.path, end, fault));
                }
            }
        }
    }

    /// `keep`: the guard's copy first, then a check of the guard, then the driver's.
    fn keep(&mut self, next: WayBack) {
        self.guard = Setting::from_word(next.setting().word());
        self.step();
        self.way = next;
        self.step();
    }

    /// The driver has just read both regulators back.
    fn seen_at(&mut self, target: &Point) {
        let now = self.uv();
        assert_eq!(now, target.rails.map(|rail| rail.target_uv));
        for (highest, now) in self.highest.iter_mut().zip(now) {
            *highest = now.max(*highest);
        }
    }

    /// `rails_before_clocks`.
    fn before_clocks(&mut self, target: &Point) {
        let next = self.way.clocks_next(&self.window, &self.values(), target);
        let next = next.expect("the voltage is there");
        self.seen_at(target);
        self.keep(next);
    }

    /// The firmware moves both regulators, one register write at a time.
    fn volt_set(&mut self, target: &Point) {
        let code = code_of(target.rails[0].target_uv);
        for (bit, register) in VID_LINES.into_iter().enumerate() {
            self.registers.insert(register, line(code, bit));
            self.step();
        }
        let duty = 0x8000_0000 | duty_of(target.rails[1].target_uv);
        self.registers.insert(PWM[3], duty);
        self.step();
    }

    /// One checked move as `move_begin` and `move_end` make it. `arrives`: the clock is counted
    /// in time.
    fn send(&mut self, (target, order): (Point, Order), arrives: bool) {
        self.step();
        for (unit, function, _) in triplet(order) {
            if unit == CLK_UNIT {
                if order == Order::VoltageFirst {
                    self.before_clocks(&target);
                }
                self.clock = self.clock.max(target.clocks[0]);
                self.step();
                if !arrives {
                    // The rest stays unsent; the driver takes the card as at the target.
                    self.at = target;
                    return;
                }
                self.clock = target.clocks[0];
                self.step();
            } else if function == VOLT_SET {
                self.volt_set(&target);
            }
        }
        let next = WayBack::arrived(&self.window, &self.values(), &target);
        self.seen_at(&target);
        self.keep(next.expect("the voltage is there"));
        self.at = target;
    }

    /// The plan's voltages of a rung.
    fn rung_uv(&self, rung: usize) -> [u32; RAILS] {
        let point = self.plan.point(rung).unwrap();
        point.rails.map(|rail| rail.target_uv)
    }

    fn caps(&self) -> [u32; RAILS] {
        window_caps(self.window.vid_floor(), self.window.pwm_cap(), PERIOD)
    }

    fn jump(&mut self, path: &'static str, from: Option<usize>, to: usize, arrives: bool) {
        self.path = path;
        let checked = self.plan.check_jump(from, to, &self.at, self.caps());
        self.send(checked.unwrap(), arrives);
    }

    fn limit(&mut self, path: &'static str, from: usize, to: usize, arrives: bool) {
        self.path = path;
        let (plan, caps) = (self.plan, self.caps());
        let checked = plan.check_limit_jump(from, to, plan.aim(), &self.at, caps);
        self.send(checked.unwrap(), arrives);
    }

    /// The driver's start: the first point, stage 1, stage 2. Returns the rung held.
    fn climb(&mut self) -> usize {
        let (one, two) = (self.plan.top, self.plan.high.unwrap());
        self.jump("start, first point", None, 0, true);
        self.jump("start, stage 1", Some(0), one, true);
        self.jump("start, stage 2", Some(one), two, true);
        self.path = "hold";
        self.step();
        two
    }

    /// The unload from the rung held: today's teardown ends at the boot setting.
    fn unload(&mut self, held: usize) {
        if held != 0 {
            self.limit("walk down", held, 0, true);
        }
        let boot = self.window.boot();
        assert_eq!(self.way.at_end(boot), boot);
        assert!(self.finish());
        assert_eq!(self.window.verify(&self.values(), boot), 0);
    }

    fn all_covered(&self) {
        assert!(self.seen.tried > 100);
        assert!(self.seen.short.is_empty(), "{:?}", self.seen.short.first());
    }
}

const CARDS: [u8; 2] = [0x0a, 0x09];

/// Paths 1 to 3, 6, 8, 10, 11 and 12 of a plain load: the start, the hold, the unload.
#[test]
fn a_cycle_that_ends_anywhere_in_a_plain_load_keeps_the_voltage_of_its_clock() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        let held = card.climb();
        assert_eq!(card.clock, 2_657_000);
        let top = card.rung_uv(held);
        assert_eq!(card.uv(), top);
        assert_eq!(card.highest, top);
        card.unload(held);
        assert_eq!(card.uv(), card.boot_uv);
        card.all_covered();
    }
}

/// Paths 4 and 5: every move of a clock limit, down from the top and back up, idle (rung 0)
/// included, and the unload from there.
#[test]
fn a_cycle_that_ends_in_a_limit_move_keeps_the_voltage_of_its_clock() {
    for bus in CARDS {
        let mut held = Model::cold(bus);
        let top = held.climb();
        held.seen = Seen::default();
        for rung in 0..top {
            let mut card = held.clone();
            card.limit("limit down", top, rung, true);
            card.path = "hold at a limit";
            card.step();
            let mut below = card.clone();
            below.unload(rung);
            below.all_covered();
            card.limit("limit up", rung, top, true);
            card.unload(top);
            card.all_covered();
        }
    }
}

/// Moves whose clock is not counted in time, with the way back or down that follows them.
#[test]
fn a_move_that_does_not_arrive_keeps_the_higher_voltage() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        let (one, two) = (card.plan.top, card.plan.high.unwrap());
        card.jump("start, first point", None, 0, true);
        card.jump("start, stage 1", Some(0), one, true);
        card.jump("stage 2 late", Some(one), two, false);
        let stage_2 = card.way;
        card.jump("back to stage 1 late", Some(two), one, false);
        assert_eq!(card.way, stage_2, "stage 2's clock may still run");
        card.jump("back to stage 1", Some(one), 0, true);
        card.unload(0);
        card.all_covered();

        let mut card = Model::cold(bus);
        let top = card.climb();
        for rung in [0, 1, top / 2, top - 1] {
            let mut card = card.clone();
            card.limit("limit down late", top, rung, false);
            card.limit("back up after it", rung, top, true);
            card.unload(top);
            card.all_covered();
        }
    }
}

/// The ladder without the plan (`gp100_pmu_perf=0`): one rung at a time, up and down.
#[test]
fn the_ladder_rung_by_rung_keeps_the_voltage_of_its_clock() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        card.path = "ladder";
        let (rungs, top) = (card.plan.rungs, card.plan.rungs.len() - 1);
        let mut from = None;
        for to in (0..=top).chain((0..top).rev()) {
            let checked = check_move_with(rungs, from, to, &card.at, card.caps(), 0);
            card.send(checked.unwrap(), true);
            from = Some(to);
        }
        card.unload(0);
        card.all_covered();
    }
}

/// Path 9: with the controllers on, the firmware adds up to three steps by itself.
#[test]
fn a_trip_with_the_controllers_on_goes_back_to_the_held_voltage() {
    for bus in CARDS {
        for extra in 1..=3 {
            let mut card = Model::cold(bus);
            card.jump("start, first point", None, 0, true);
            let one = card.plan.top;
            card.jump("start, stage 1", Some(0), one, true);
            let held = card.uv();
            let mut target = card.at;
            for rail in &mut target.rails {
                rail.target_uv += extra * STEP_UV;
            }
            card.path = "controllers";
            card.volt_set(&target);
            assert!(card.put_back(card.way.setting()));
            assert_eq!(card.uv(), held);
            card.all_covered();
        }
    }
}

/// A trip under a high clock leaves the voltage as it was, and the next load starts from
/// there: clocks down first, and enough voltage at every step.
#[test]
fn the_next_load_after_a_trip_starts_with_enough_voltage() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        card.climb();
        let held = card.uv();
        card.fault(Fault::CodeTooHigh);
        assert!(card.put_back(card.guard) && card.finish());
        assert_eq!((card.uv(), card.clock), (held, 2_657_000));

        let registers = card.registers.clone();
        let mut next = Model::load(bus, registers, card.boot_uv, card.clock);
        let first = next.plan.check_jump(None, 0, &next.at, next.caps());
        assert_eq!(first.unwrap().1, Order::ClockFirst);
        next.step();
        let top = next.climb();
        next.unload(top);
        assert_eq!(next.uv(), held, "its own boot setting");
        next.all_covered();
    }
}

/// The model finds the fault it was written for: with the boot setting as the way back, every
/// path above the first point falls short.
#[test]
fn the_boot_setting_as_the_way_back_falls_short() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        card.old_rule = true;
        let top = card.climb();
        card.limit("limit down", top, top / 2, true);
        card.limit("limit up", top / 2, top, true);
        card.jump("walk down", Some(top), 0, true);
        let short = |path: &str| {
            let of_path = card.seen.short.iter().filter(|s| s.0 == path);
            of_path.count()
        };
        assert_eq!(short("start, first point"), 0);
        for path in ["start, stage 1", "start, stage 2", "walk down"] {
            assert!(short(path) > 0, "{path}");
        }
        assert!(short("limit down") > 0 && short("limit up") > 0);
        assert_eq!(short("hold"), ENDS.len() * FAULTS.len());
    }
}

/// The clock request waits for both regulators: one that has not moved gives no way back.
#[test]
fn no_setting_is_kept_before_both_regulators_are_there() {
    for bus in CARDS {
        let mut card = Model::cold(bus);
        card.jump("start, first point", None, 0, true);
        let target = card.plan.point(card.plan.top).unwrap();
        let (before, way) = (card.registers.clone(), card.way);
        let next = |card: &Model| way.clocks_next(&card.window, &card.values(), &target);
        assert_eq!(next(&card), None);
        for register in VID_LINES.into_iter().chain([PWM[3]]) {
            card.volt_set(&target);
            assert!(next(&card).is_some_and(|next| next.raised && next != way));
            let old = before[&register];
            if card.registers[&register] != old {
                card.registers.insert(register, old);
                assert_eq!(next(&card), None, "{register:x}");
                let arrived = WayBack::arrived(&card.window, &card.values(), &target);
                assert_eq!(arrived, None);
            }
        }
        assert_eq!(card.way, way);
        // Above the guard's cap: a breach, not a setting, whatever was asked for.
        card.registers.insert(PWM[3], card.window.pwm_cap() + 1);
        let mut above = target;
        above.rails[1].target_uv = card.uv()[1];
        let next = way.clocks_next(&card.window, &card.values(), &above);
        assert_eq!(next, None);
    }
}

/// A move that lets the clocks go first never raises the GPC clock above what the setting
/// covers, for every pair of rungs: only a move with the voltage first needs `clocks_next`.
#[test]
fn the_clocks_go_first_only_when_the_gpc_clock_does_not_rise() {
    for bus in CARDS {
        let plan = plan(0, bus, 0, 0, PlanTop::Stock).unwrap();
        for from in 0..plan.rungs.len() {
            for to in 0..plan.rungs.len() {
                let (a, b) = (plan.point(from).unwrap(), plan.point(to).unwrap());
                if order(&a, &b) == Some(Order::ClockFirst) {
                    assert!(b.clocks[0] <= a.clocks[0], "{from} to {to}");
                }
            }
        }
    }
}

/// Path 7, the old test steps: one step up at the first point's clocks, and 1037 MHz at the
/// boot voltages.
#[test]
fn the_test_steps_keep_what_was_read_before_the_clocks() {
    for bus in CARDS {
        let cold = Model::cold(bus);
        let boot = cold.window.boot();
        assert_eq!((cold.way.setting(), cold.way.at_end(boot)), (boot, boot));
        let to = |raise_uv: u32, clock: u32| {
            let mut target = cold.at;
            for rail in &mut target.rails {
                rail.target_uv += raise_uv;
            }
            target.clocks[0] = clock;
            target
        };
        let kept = |target: Point| {
            let mut card = cold.clone();
            card.volt_set(&target);
            card.before_clocks(&target);
            card.all_covered();
            card.way
        };
        let raised = kept(to(STEP_UV, FFR_LIMIT_KHZ));
        assert_ne!(raised.setting(), boot);
        assert_eq!(raised.at_end(boot), boot);
        let second = kept(to(0, 1_037_000));
        assert_eq!((second.setting(), second.at_end(boot)), (boot, boot));
    }
}

/// Before the clocks have arrived neither regulator's setting goes down, whatever is read.
#[test]
fn the_kept_setting_goes_down_only_when_a_move_is_complete() {
    let mut card = Model::cold(0x0a);
    let top = card.climb();
    let (boot, high) = (card.window.boot(), card.way);
    let first = card.plan.point(0).unwrap();
    card.volt_set(&first);
    let still = high.clocks_next(&card.window, &card.values(), &first);
    assert_eq!(still, Some(high));
    let down = WayBack::arrived(&card.window, &card.values(), &first).unwrap();
    assert_ne!(down.setting(), high.setting());
    assert_eq!(high.at_end(boot), high.setting());
    assert_eq!(down.at_end(boot), boot);
    assert_eq!(card.rung_uv(top), [800_000; RAILS]);
}
