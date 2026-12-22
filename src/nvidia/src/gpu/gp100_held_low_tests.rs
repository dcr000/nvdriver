extern crate std;

use super::*;
use crate::gpu::gp100_app_clock::{target_rung, Blocked, UpFailures};
use crate::gpu::gp100_idle::target_limit;
use crate::gpu::gp100_ladder::{self, Left, Outcome, PlanTop};
use crate::gpu::gp100_move_watch::{
    after_leg, Leg, LegEnd, LimitLeg, Step, Then, Watch, HELD_LOW_CODE,
};
use crate::gpu::gp100_operating_point::Order;
use std::vec::Vec;

fn plan_0a() -> gp100_ladder::Plan {
    gp100_ladder::plan(0, 0x0a, 0, 0, PlanTop::Stock).unwrap()
}

fn card_plan(bus: u8, top: PlanTop) -> gp100_ladder::Plan {
    gp100_ladder::plan(0, bus, 0, 0, top).unwrap()
}

/// A move's watch as `Rtos::rung_move` runs it: a sample every `pass_ms` from 4 ms after the
/// clock request, each into the watch, the span and the stage candidate (`Rtos::move_sample`),
/// until the watch ends. `khz` gets the sample's number (from 0) and its ms.
fn watched(
    mut stage: Stage,
    clock: u32,
    pass_ms: u32,
    khz: impl Fn(u32, u32) -> u32,
) -> (Step, Span, Stage, Watch) {
    let start = 50_000u64;
    let mut watch = Watch::new(clock, start);
    let mut span = Span::NEW;
    let (mut index, mut ms) = (0u32, 4u32);
    loop {
        let sample = khz(index, ms);
        span.feed(sample);
        stage.feed(sample);
        match watch.feed(start + u64::from(ms), sample) {
            Step::Wait => {
                index += 1;
                ms += pass_ms;
            }
            step => return (step, span, stage, watch),
        }
    }
}

/// The counter of a warm climb of 2026-12-22 (card 0a, rung 0 to stage 1): the boot value
/// until `settled_ms`, then the clock of the rung below stage 1, between `low` and `high`,
/// with `last` as sample number `samples`. The notes give the boot value (`RUNG_WATCH`'s
/// lowest sample), `low`, `high`, `last` and the count (`RUNG_ARRIVAL`); how long the boot
/// value stayed is not noted (the counter updates about every 1020 ms).
fn warm(
    settled_ms: u32,
    boot: u32,
    [low, high, last]: [u32; 3],
    samples: u32,
) -> impl Fn(u32, u32) -> u32 {
    move |index, ms| {
        if ms < settled_ms {
            boot
        } else if index + 1 == samples {
            last
        } else if index % 2 == 0 {
            low
        } else {
            high
        }
    }
}

/// What `STAGE_HELD_LOW` carries of the last run: lowest, highest, samples.
fn last_run(stage: &Stage) -> [u32; 3] {
    [stage.run.min, stage.run.max, stage.run.samples]
}

/// The first run: 79 samples, last 2505995, 2505991..2506035, boot value 479123.
const RUN_1: [u32; 3] = [2_505_991, 2_506_035, 2_505_995];
/// The second run: 78 samples, last 2505939, 2505933..2505943, boot value 479070.
const RUN_2: [u32; 3] = [2_505_933, 2_505_943, 2_505_939];

/// The failed move of report 52: 75 samples, all 2505907..2505953 kHz.
fn report_52_span() -> Span {
    let mut span = Span::NEW;
    for index in 0..75u32 {
        span.feed(if index % 3 == 0 { 2_505_907 } else { 2_505_953 });
    }
    span
}

#[test]
fn card_0a_rungs_2d_and_2e_share_their_rails_2f_does_not() {
    let plan = plan_0a();
    let (p2d, p2e, p2f) = (
        plan.point(0x2d).unwrap(),
        plan.point(0x2e).unwrap(),
        plan.point(0x2f).unwrap(),
    );
    assert_eq!((p2d.clocks[0], p2e.clocks[0]), (2_505_000, 2_531_000));
    assert_eq!(
        (p2d.rails[0].target_uv, p2d.rails[1].target_uv),
        (762_500, 762_500)
    );
    assert!(same_rails(&p2d, &p2e));
    assert!(!same_rails(&p2e, &p2f));
    // Only a limit move up between equal rails is a candidate.
    assert!(Low::begin(true, true, &p2d, &p2e).eligible);
    assert!(!Low::begin(false, true, &p2d, &p2e).eligible);
    assert!(!Low::begin(true, false, &p2e, &p2d).eligible);
    assert!(!Low::begin(true, true, &p2e, &p2f).eligible);
}

#[test]
fn the_report_52_move_is_held_low() {
    let plan = plan_0a();
    let (p2d, p2e) = (plan.point(0x2d).unwrap(), plan.point(0x2e).unwrap());
    let mut low = Low::begin(true, true, &p2d, &p2e);
    low.span = report_52_span();
    assert!(low.holds(p2e.clocks[0]));
    assert_eq!(low.origin_rails, [762_500, 762_500]);
    // The same samples on a move from 0x2e to 0x2f (higher rails) stay a failure.
    let p2f = plan.point(0x2f).unwrap();
    let mut other = Low::begin(true, true, &p2e, &p2f);
    other.span = report_52_span();
    assert!(!other.holds(p2f.clocks[0]));
}

#[test]
fn anything_else_stays_a_failure() {
    let (origin, target) = (2_505_000, 2_531_000);
    assert!(held_low(origin, target, &report_52_span()));
    // A refused sample request.
    let mut span = report_52_span();
    span.refused = true;
    assert!(!held_low(origin, target, &span));
    // A sample without a reading.
    let mut span = report_52_span();
    span.feed(0);
    assert!(!held_low(origin, target, &span));
    // Too few samples (the watch did not run its time).
    let mut span = Span::NEW;
    for _ in 0..MIN_SAMPLES - 1 {
        span.feed(2_505_950);
    }
    assert!(!held_low(origin, target, &span));
    span.feed(2_505_950);
    assert!(held_low(origin, target, &span));
    // Below the origin's tolerance (2505000 - 5010 = 2499990).
    let mut span = report_52_span();
    span.feed(2_499_989);
    assert!(!held_low(origin, target, &span));
    let mut span = report_52_span();
    span.feed(2_501_500);
    assert!(held_low(origin, target, &span));
    // Not steady: a spread over 0.2 % of the origin's clock (5010 kHz).
    let mut span = report_52_span();
    span.feed(2_511_000);
    assert!(!held_low(origin, target, &span));
    // Close to the target (within its 0.2 %, 2531000 - 5062): moving, not held low.
    let mut span = Span::NEW;
    for _ in 0..75 {
        span.feed(2_526_000);
    }
    assert!(!held_low(origin, target, &span));
    // Between the rungs but not steady near the origin (on the way up): failure.
    let mut span = Span::NEW;
    for index in 0..75 {
        span.feed(2_505_900 + index * 300);
    }
    assert!(!held_low(origin, target, &span));
    // A move down or to the same clock is never held low.
    assert!(!held_low(target, origin, &report_52_span()));
    assert!(!held_low(origin, origin, &report_52_span()));
}

#[test]
fn the_candidate_stays_small() {
    assert!(core::mem::size_of::<Low>() <= 64);
}

#[test]
fn stage_1_has_a_twin_below_on_cards_0a_and_09_only() {
    let plan = plan_0a();
    let rungs = plan.rungs;
    assert_eq!((plan.top, plan.high), (0x2e, Some(0x31)));
    assert!(twins(&rungs[0x2d], &rungs[0x2e]));
    // One step of the counter apart: 99 and 100 times 25312.5 kHz, cut to whole MHz.
    let steps = |count: u32| count * 50_625 / 2 / 1000 * 1000;
    assert_eq!(steps(99), rungs[0x2d].clocks[0]);
    assert_eq!(steps(100), rungs[0x2e].clocks[0]);
    // Not the other way round, not with itself, not with higher rails above.
    assert!(!twins(&rungs[0x2e], &rungs[0x2d]));
    assert!(!twins(&rungs[0x2e], &rungs[0x2e]));
    assert!(!twins(&rungs[0x2e], &rungs[0x2f]));
    // Stage 2's rung below has lower rails.
    assert!(!twins(&rungs[0x30], &rungs[0x31]));
    // The same voltages, but other clocks differ (1974000 and 1999000).
    assert_eq!(rungs[28].target_uv, rungs[29].target_uv);
    assert_eq!(rungs[28].stock_uv, rungs[29].stock_uv);
    assert!(!twins(&rungs[28], &rungs[29]));
    // The same table voltages and other clocks, but NVIDIA's driver sent another voltage.
    assert_eq!(rungs[0].target_uv, rungs[1].target_uv);
    assert_eq!(rungs[0].clocks[1..], rungs[1].clocks[1..]);
    assert!(!twins(&rungs[0], &rungs[1]));

    // Only the plan's stage 1 is a candidate.
    assert_eq!(twin_clock(&plan, 0x2e), 2_505_000);
    assert_eq!(Stage::begin(&plan, 0x2e).twin_clock, 2_505_000);
    for rung in [0, 0x2d, 0x2f, 0x31, 0x32, usize::MAX] {
        assert_eq!(twin_clock(&plan, rung), 0);
        assert_eq!(Stage::begin(&plan, rung), Stage::NONE);
    }
    let stage_one_only = card_plan(0x0a, PlanTop::StageOne);
    assert_eq!(stage_one_only.high, None);
    assert_eq!(twin_clock(&stage_one_only, 0x2e), 2_505_000);
    // Card 09: stage 1 is rung 0x2b, with the same twin below.
    let plan_09 = card_plan(0x09, PlanTop::Stock);
    assert_eq!(plan_09.top, 0x2b);
    assert_eq!(twin_clock(&plan_09, 0x2b), 2_505_000);
    // The three-rung ladders: stage 1 is rung 1, right above rung 0, which is no twin.
    for bus in [0x01, 0x02, 0x03] {
        let plan = card_plan(bus, PlanTop::Stock);
        assert_eq!(plan.top, 1);
        for rung in 0..plan.rungs.len() {
            assert_eq!(twin_clock(&plan, rung), 0);
        }
    }
    // A plan whose stage 1 is rung 0 has no rung below.
    let flat = gp100_ladder::Plan {
        top: 0,
        high: None,
        ..plan
    };
    assert_eq!(twin_clock(&flat, 0), 0);
}

#[test]
fn the_two_warm_climbs_of_card_0a_are_held_low() {
    let plan = plan_0a();
    let first = plan.point(plan.top).unwrap();
    let clock = first.clocks[0];
    assert_eq!(clock, 2_531_000);
    // The rails both runs read back on all four readings.
    assert_eq!(first.rails.map(|rail| rail.target_uv), [762_500, 762_500]);
    let begun = Stage::begin(&plan, plan.top);

    // 60 to 63 C at the climb; a pass took about 103 ms.
    let counter = warm(1020, 479_123, RUN_1, 79);
    let (step, span, stage, watch) = watched(begun, clock, 103, counter);
    assert_eq!(step, Step::NotArrived);
    // `RUNG_ARRIVAL` and `RUNG_WATCH` as the card noted them.
    assert_eq!(
        watch.notes(),
        [u32::MAX, 2_505_995, 79, 2_505_991, 2_506_035]
    );
    let [off, lowest, gaps, _] = watch.watch_notes();
    assert_eq!((off, lowest, gaps), (79, 479_123, 0));
    assert!(stage.holds(clock, &span, true));
    // The run after the boot value.
    assert_eq!(last_run(&stage), [2_505_991, 2_506_035, 69]);
    // The boot value keeps the plain rule away, whatever the move.
    assert!(!held_low(2_505_000, clock, &span));

    // The second run, 60 C: a pass took about 104 ms.
    let counter = warm(1020, 479_070, RUN_2, 78);
    let (step, span, stage, watch) = watched(begun, clock, 104, counter);
    assert_eq!(step, Step::NotArrived);
    assert_eq!(
        watch.notes(),
        [u32::MAX, 2_505_939, 78, 2_505_933, 2_505_943]
    );
    let [off, lowest, gaps, _] = watch.watch_notes();
    assert_eq!((off, lowest, gaps), (78, 479_070, 0));
    assert!(stage.holds(clock, &span, true));
    assert_eq!(last_run(&stage), [2_505_933, 2_505_943, 68]);

    // The boot value for three counter windows still leaves enough samples; four do not.
    let (_, span, stage, _) = watched(begun, clock, 103, warm(3060, 479_123, RUN_1, 79));
    assert_eq!(stage.run.samples, 49);
    assert!(stage.holds(clock, &span, true));
    let (_, span, stage, _) = watched(begun, clock, 103, warm(4080, 479_123, RUN_1, 79));
    assert_eq!(stage.run.samples, 39);
    assert!(!stage.holds(clock, &span, true));

    // Card 09's stage 1 (rung 0x2b, the same two clocks) by the same rule.
    let plan_09 = card_plan(0x09, PlanTop::Stock);
    let begun_09 = Stage::begin(&plan_09, plan_09.top);
    let (_, span, stage, _) = watched(begun_09, clock, 103, warm(1020, 479_123, RUN_1, 79));
    assert!(stage.holds(clock, &span, true));
}

#[test]
fn anything_else_at_stage_1_stays_a_failure() {
    let plan = plan_0a();
    let clock = plan.point(plan.top).unwrap().clocks[0];
    let begun = Stage::begin(&plan, plan.top);
    let run_1 = || warm(1020, 479_123, RUN_1, 79);
    let (_, span, stage, _) = watched(begun, clock, 103, run_1());
    assert!(stage.holds(clock, &span, true));

    // A rail reading that is not the stage's target (or the voltage request not sent first).
    assert!(!stage.holds(clock, &span, false));
    // A sample request that did not answer 0 (`Rtos::move_sample`).
    let mut refused = span;
    refused.refused = true;
    assert!(!stage.holds(clock, &refused, true));
    // A sample without a reading anywhere in the watch, even before the run.
    let zero_first = |index: u32, ms: u32| if index == 0 { 0 } else { run_1()(index, ms) };
    let (_, span_0, stage_0, _) = watched(begun, clock, 103, zero_first);
    assert_eq!((span_0.zeros, stage_0.run.samples), (1, 69));
    assert!(!stage_0.holds(clock, &span_0, true));
    // Not a candidate: any other move, stage 2, a card without the twin.
    let (_, span_n, none, _) = watched(Stage::NONE, clock, 103, run_1());
    assert_eq!(none, Stage::NONE);
    assert!(!none.holds(clock, &span_n, true));
    assert!(!stage_held_low(0, clock, &span, &stage.run));

    let steady = |khz: u32| move |_: u32, _: u32| khz;
    let held = |counter: &dyn Fn(u32, u32) -> u32| {
        let (step, span, stage, _) = watched(begun, clock, 103, counter);
        (step, stage.holds(clock, &span, true))
    };
    // The twin's clock from the first sample (the limit move of report 52) would hold too.
    assert_eq!(held(&steady(2_505_950)), (Step::NotArrived, true));
    // Within 0.2 % of the twin's clock (2505000 +- 5010), not a kHz more.
    assert_eq!(held(&steady(2_499_990)), (Step::NotArrived, true));
    assert_eq!(held(&steady(2_499_989)), (Step::NotArrived, false));
    assert_eq!(held(&steady(2_510_010)), (Step::NotArrived, true));
    assert_eq!(held(&steady(2_510_011)), (Step::NotArrived, false));
    // Further under the stage: a step lower (2 %), the rung below the twin (3 %), the boot
    // clock.
    for khz in [2_480_625, 2_455_000, 479_123] {
        assert_eq!(held(&steady(khz)), (Step::NotArrived, false));
    }
    // Between the twin and the stage, and just under the stage's own 0.2 %.
    for khz in [2_518_000, 2_525_937] {
        assert_eq!(held(&steady(khz)), (Step::NotArrived, false));
    }
    // At the stage's clock: a normal arrival, never held low.
    for khz in [2_525_938, 2_531_000, 2_531_250] {
        assert_eq!(held(&steady(khz)), (Step::Arrived, false));
    }
    // Not steady: inside the twin's 0.2 % on both sides, 9000 kHz apart (0.2 % is 5010).
    let wide = |index: u32, _: u32| 2_500_500 + 9000 * (index % 2);
    assert_eq!(held(&wide), (Step::NotArrived, false));
    // Steady for most of the watch, then one sample elsewhere: the run starts again.
    for stray in [2_531_250u32, 2_480_625, 479_123] {
        let late = move |index: u32, _: u32| if index == 60 { stray } else { 2_505_950 };
        assert_eq!(held(&late), (Step::NotArrived, false));
    }
    // On the way up at the end of the watch: the last samples are not the twin's.
    let leaving = |index: u32, _: u32| if index < 70 { 2_505_950 } else { 2_520_000u32 };
    assert_eq!(held(&leaving), (Step::NotArrived, false));

    // Too few samples, on the rule itself: `MIN_SAMPLES` in the run.
    let (mut all, mut run) = (Span::NEW, Span::NEW);
    for _ in 0..MIN_SAMPLES - 1 {
        all.feed(2_505_950);
        run.feed(2_505_950);
    }
    assert!(!stage_held_low(2_505_000, clock, &all, &run));
    all.feed(2_505_950);
    run.feed(2_505_950);
    assert!(stage_held_low(2_505_000, clock, &all, &run));
    // A run that passes the twin's 0.2 % is refused even when the plain rule would take it.
    run.feed(2_510_011);
    assert!(held_low(2_505_000, clock, &run));
    assert!(!stage_held_low(2_505_000, clock, &all, &run));
}

#[test]
fn the_stage_candidate_stays_small_and_shares_the_held_low_code() {
    assert!(core::mem::size_of::<Stage>() <= 64);
    assert_eq!(Left::HeldLow as u32, HELD_LOW_CODE);
}

/// One card that holds the plan, as `Rtos::follow_limit`, `leg_begin`, `watch_step` and
/// `leg_ended` run its limit moves (no application clock limit, no power cap): every move goes
/// through `Plan::check_limit_jump`, `Low`, `Watch`, `after_leg`, `UpFailures` and `Blocked`, and
/// the 0x1000 counter reads the last clock until its next update, then the clock the chip gives.
struct Hold<'a> {
    plan: &'a gp100_ladder::Plan,
    /// The rung the climb held (`Rtos::plan_rung`).
    plan_rung: usize,
    /// GPC clocks (kHz, doubled) that the warm chip runs one step of 25312.5 kHz lower.
    one_step_low: &'a [u32],
    now: u64,
    rung: usize,
    idle: bool,
    moving: Option<(LimitLeg, Point, Order, Low, Watch)>,
    failures: UpFailures,
    blocked: Option<Blocked>,
    /// The counter's value before and after the last clock request, and when that went out.
    counter: (u32, u32, u64),
    /// (leg, from, to, code) of every leg that ended (`LIMIT_DONE`, `LIMIT_BACK`).
    ended: Vec<(Leg, usize, usize, u32)>,
    /// Every point asked for.
    asked: Vec<Point>,
    /// `Then::Release`: the plan ended, the card stays at its boot clocks until the next load.
    released: bool,
}

impl<'a> Hold<'a> {
    fn new(plan: &'a gp100_ladder::Plan, plan_rung: usize, one_step_low: &'a [u32]) -> Self {
        let mut hold = Self {
            plan,
            plan_rung,
            one_step_low,
            now: 1_000_000,
            rung: plan_rung,
            idle: false,
            moving: None,
            failures: UpFailures::NONE,
            blocked: None,
            counter: (0, 0, 0),
            ended: Vec::new(),
            asked: Vec::new(),
            released: false,
        };
        let clock = hold.settled(plan.rungs[plan_rung].clocks[0]);
        hold.counter = (clock, clock, 0);
        hold
    }

    /// The clock the chip gives for a request: a whole number of steps, one less for a clock in
    /// `one_step_low`; the boot value at rung 0 (open loop).
    fn settled(&self, clock: u32) -> u32 {
        if clock <= gp100_ladder::FFR_LIMIT_KHZ {
            return 479_123;
        }
        let low = self.one_step_low.contains(&clock);
        let steps = (clock * 2).div_ceil(50_625) - u32::from(low);
        steps * 50_625 / 2
    }

    fn sample(&self) -> u32 {
        let (before, after, since) = self.counter;
        if self.now < since + 1020 {
            before
        } else {
            after
        }
    }

    fn begin(&mut self, leg: LimitLeg, at: Point) {
        let (from, to) = leg.rungs();
        let (plan, cap) = (self.plan, [u32::MAX; RAILS]);
        let checked = plan.check_limit_jump(from, to, leg.ceiling, &at, cap);
        let (target, order) = checked.unwrap();
        self.asked.push(target);
        let clock = target.clocks[0];
        self.counter = (self.sample(), self.settled(clock), self.now);
        let low = Low::begin(true, to > from, &at, &target);
        let watch = Watch::new(clock, self.now);
        self.moving = Some((leg, target, order, low, watch));
        self.watch();
    }

    /// The next sample of the move watched, and its end.
    fn watch(&mut self) {
        let Some((leg, target, order, mut low, mut watch)) = self.moving.take() else {
            return;
        };
        let khz = self.sample();
        low.span.feed(khz);
        let step = watch.feed(self.now, khz);
        // `missed_move`: all rails read the targets when the voltage went first.
        let rails = order == Order::VoltageFirst;
        let end = match step {
            Step::Wait => {
                self.moving = Some((leg, target, order, low, watch));
                return;
            }
            Step::Arrived => LegEnd::Arrived,
            Step::NotArrived if rails && low.holds(target.clocks[0]) => LegEnd::HeldLow,
            Step::NotArrived => LegEnd::Sent(Outcome::NotArrived),
        };
        let after = after_leg(leg, end);
        self.rung = after.rung.unwrap_or(self.rung);
        let (from, to) = leg.rungs();
        self.ended.push((leg.leg, from, to, after.code));
        match after.then {
            Then::ArrivedUp => self.failures.arrived_up(),
            Then::BackHeld => {
                let (held, failed, now) = (leg.from, leg.to, self.now);
                assert!(failed > held, "the idle drop arrives");
                self.blocked = Some(Blocked {
                    rung: failed,
                    limit: None,
                    at_ms: now,
                });
                self.failures.failed_up(self.plan, held, failed, now);
            }
            Then::Back => self.begin(leg.back(), target),
            Then::Release => self.released = true,
            Then::Hold | Then::HeldLow => {}
            Then::Block | Then::Tripped => panic!("{after:?}"),
        }
    }

    /// One tick: the watch's sample, then `follow_limit` when no move is watched.
    fn tick(&mut self) {
        self.now += 100;
        self.watch();
        if self.moving.is_some() || self.released {
            return;
        }
        let (rungs, now) = (self.plan.rungs, self.now);
        self.failures.expire(now);
        self.blocked = self.blocked.filter(|b| !b.expired(now));
        let stopped = self.failures.stopped();
        let idle = self.idle && !stopped;
        let limit = target_limit(None, idle, rungs[0].clocks[0]);
        let ceiling = self.failures.ceiling(self.plan_rung);
        let to = target_rung(rungs, ceiling, limit, idle);
        let blocked = self.blocked.is_some_and(|b| b.blocks(to, None));
        if to == self.rung || blocked || (stopped && to > self.rung) {
            return;
        }
        let at = self.plan.point(self.rung).unwrap();
        let leg = LimitLeg {
            leg: Leg::Limit,
            from: self.rung,
            to,
            ceiling: self.plan_rung,
            limit: None,
            idle,
        };
        self.begin(leg, at);
    }

    fn run(&mut self, seconds: u64) {
        for _ in 0..seconds * 10 {
            self.tick();
        }
    }

    /// The legs ended since the last call.
    fn legs(&mut self) -> Vec<(Leg, usize, usize, u32)> {
        std::mem::take(&mut self.ended)
    }
}

/// The later climb of a card that is still warm (held low at stage 1 since the load): the wake
/// from the idle point is a limit move from rung 0, whose rails are lower, so it cannot end held
/// low. It misses stage 1, goes back to rung 0 and takes the twin, which is the clock the chip
/// gives at the same voltage. The plan does not end, and it does not loop: stage 1 is tried again
/// after `COOLDOWN_MS`, from the twin, and that move ends held low.
#[test]
fn a_warm_wake_takes_the_twin_and_the_plan_goes_on() {
    for (bus, top, rails) in [(0x0a, 0x2e, 762_500), (0x09, 0x2b, 806_250)] {
        let plan = card_plan(bus, PlanTop::Stock);
        let stage = plan.point(top).unwrap();
        assert_eq!((plan.top, stage.clocks[0]), (top, 2_531_000));
        assert_eq!(stage.rails.map(|rail| rail.target_uv), [rails; RAILS]);
        let mut card = Hold::new(&plan, top, &[2_531_000]);
        assert_eq!(card.sample(), 2_505_937);
        for _ in 0..20 {
            card.idle = true;
            card.run(60);
            assert_eq!(card.legs(), [(Leg::Limit, top, 0, 0)]);
            card.idle = false;
            card.run(13);
            assert_eq!(
                card.legs(),
                [
                    (Leg::Limit, 0, top, 1),
                    (Leg::Back, top, 0, 0),
                    (Leg::Limit, 0, top - 1, 0),
                ]
            );
            assert_eq!((card.rung, card.sample()), (top - 1, 2_505_937));
            assert_eq!(card.failures.failures(), 0);
            // Idle and wake inside the cool-down: straight to the twin.
            card.idle = true;
            card.run(60);
            card.idle = false;
            card.run(60);
            assert_eq!(
                card.legs(),
                [(Leg::Limit, top - 1, 0, 0), (Leg::Limit, 0, top - 1, 0)]
            );
            // The cool-down passes under load: held low at stage 1, then nothing moves for the
            // rest of the hour.
            card.run(3600);
            assert_eq!(card.legs(), [(Leg::Limit, top - 1, top, HELD_LOW_CODE)]);
            assert_eq!((card.rung, card.sample()), (top, 2_505_937));
            assert!(!card.released && !card.failures.stopped());
        }
        // No point past stage 1 was asked for.
        for point in &card.asked {
            assert!(point.clocks[0] <= stage.clocks[0]);
            for rail in 0..RAILS {
                assert!(point.rails[rail].target_uv <= stage.rails[rail].target_uv);
            }
        }
    }
}

/// The same wake of a card that was loaded cool and holds stage 2: stage 2 is asked for first.
/// When the warm chip misses that as well (not seen so far), stage 1 and the twin follow, one
/// failure short of the hard stop.
#[test]
fn a_warm_wake_to_stage_2_goes_on_too() {
    for bus in [0x0a, 0x09] {
        let plan = card_plan(bus, PlanTop::Stock);
        let (top, high) = (plan.top, plan.high.unwrap());
        let mut card = Hold::new(&plan, high, &[2_531_000]);
        card.idle = true;
        card.run(60);
        card.idle = false;
        card.run(60);
        assert_eq!(
            card.legs(),
            [(Leg::Limit, high, 0, 0), (Leg::Limit, 0, high, 0)]
        );

        let misses = [2_531_000, plan.rungs[high].clocks[0]];
        let mut card = Hold::new(&plan, high, &misses);
        card.rung = 0;
        card.run(60);
        assert_eq!(
            card.legs(),
            [
                (Leg::Limit, 0, high, 1),
                (Leg::Back, high, 0, 0),
                (Leg::Limit, 0, top, 1),
                (Leg::Back, top, 0, 0),
                (Leg::Limit, 0, top - 1, 0),
            ]
        );
        assert_eq!((card.rung, card.failures.failures()), (top - 1, 0));
        assert!(!card.released);
    }
}
