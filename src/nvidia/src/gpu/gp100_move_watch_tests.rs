extern crate std;

use super::*;
use crate::gpu::gp100_app_clock::target_rung;
use crate::gpu::gp100_idle::target_limit;
use crate::gpu::gp100_ladder::{self, Plan, PlanTop, ARRIVAL_STABLE_MS, FFR_LIMIT_KHZ};
use std::vec::Vec;

const CLOCK: u32 = 2_227_000;

fn card_plan(bus: u8) -> Plan {
    gp100_ladder::plan(0, bus, 0, 0, PlanTop::Stock).unwrap()
}

/// The watch as `Rtos::rung_arrival` ran it in one piece: a sample, the arrival, the deadline,
/// `ARRIVAL_GAP_MS` of dwell. Returns (arrived, the step of the last sample, samples).
fn one_piece(clock: u32, khz: impl Fn(u32) -> u32, pass_ms: u32) -> (bool, u32, u32) {
    let mut arrival = Arrival::default();
    let (mut now, mut samples) = (3u32, 0u32);
    loop {
        samples += 1;
        let sample = khz(now);
        if sample == 0 {
            arrival = Arrival::default();
        } else if arrival.feed(clock, sample, now) {
            return (true, now, samples);
        }
        if now >= ARRIVAL_MS {
            return (false, now, samples);
        }
        now += pass_ms;
    }
}

/// The same samples through `Watch`, `pass_ms` apart (the first 3 ms after the start).
fn across_wakes(clock: u32, khz: impl Fn(u32) -> u32, pass_ms: u32) -> (bool, u32, u32) {
    let start = 50_000u64;
    let mut watch = Watch::new(clock, start);
    let mut now = 3u32;
    loop {
        assert!(watch.due(start + u64::from(now)));
        match watch.feed(start + u64::from(now), khz(now)) {
            Step::Wait => now += pass_ms,
            step => {
                let [at, _, samples, _, _] = watch.notes();
                if step == Step::Arrived {
                    assert_eq!(at, now);
                } else {
                    assert_eq!(at, u32::MAX);
                }
                return (step == Step::Arrived, now, samples);
            }
        }
    }
}

#[test]
fn across_wakes_the_watch_is_the_one_piece_watch() {
    // Counter shapes seen on the cards: arrives after a counter window, never arrives, wanders
    // out of 0.2 % once, reads 0 for a while, and open loop at rung 0.
    let late = |now: u32| if now < 1020 { 1_594_000 } else { CLOCK + 1000 };
    let never = |_| 2_151_000;
    let wander = |now: u32| {
        if (2040..2100).contains(&now) {
            CLOCK + 9000
        } else {
            CLOCK
        }
    };
    let zero = |now: u32| if now < 700 { 0 } else { CLOCK };
    for pass in [100, 101, 104, 120] {
        for shape in [&late as &dyn Fn(u32) -> u32, &never, &wander, &zero] {
            assert_eq!(
                across_wakes(CLOCK, shape, pass),
                one_piece(CLOCK, shape, pass)
            );
        }
    }
    let open = |_| FFR_LIMIT_KHZ;
    assert_eq!(across_wakes(FFR_LIMIT_KHZ, open, 100), (true, 3, 1));
    assert_eq!(one_piece(FFR_LIMIT_KHZ, open, 100), (true, 3, 1));
    // Arrived: 1.3 s stable after the first sample in 0.2 % (the first after the counter
    // window at 1020 ms).
    assert_eq!(across_wakes(CLOCK, late, 100).1, 1103 + ARRIVAL_STABLE_MS);
    // Not arrived: the first sample at or after `ARRIVAL_MS`.
    assert_eq!(across_wakes(CLOCK, never, 100), (false, 8003, 81));
}

#[test]
fn a_sample_without_a_reading_starts_the_stable_stretch_again() {
    let start = 1_000u64;
    let mut watch = Watch::new(CLOCK, start);
    // On target from 0 to 600 ms, no reading at 700 ms, on target again from 800 ms.
    let arrived = (0..40u64).map(|pass| pass * 100).find(|&now| {
        let khz = if now == 700 { 0 } else { CLOCK };
        watch.feed(start + now, khz) == Step::Arrived
    });
    assert_eq!(arrived, Some(800 + u64::from(ARRIVAL_STABLE_MS)));
    // Every tenth sample without a reading: never 1.3 s in one piece, so never arrived.
    let mut watch = Watch::new(CLOCK, start);
    let end = (0..)
        .map(|pass| (pass, start + pass * 100))
        .map(|(pass, now)| watch.feed(now, if pass % 10 == 9 { 0 } else { CLOCK }))
        .find(|&step| step != Step::Wait);
    assert_eq!(end, Some(Step::NotArrived));
    // Open loop: a 0 is no arrival, the first reading at or under the clock is.
    let mut watch = Watch::new(FFR_LIMIT_KHZ, start);
    assert_eq!(watch.feed(start, 0), Step::Wait);
    assert_eq!(watch.feed(start + 100, FFR_LIMIT_KHZ), Step::Arrived);
}

#[test]
fn a_gap_longer_than_gap_max_starts_the_stable_stretch_again() {
    let start = 1_000u64;
    let mut watch = Watch::new(CLOCK, start);
    for now in [0, 100, 200, 300, 400, 500] {
        assert_eq!(watch.feed(start + now, CLOCK), Step::Wait);
    }
    // The lock was busy for 900 ms: the one-piece watch would have arrived at 1400 on two
    // samples 1.4 s apart; here the stretch starts again at 1400.
    assert_eq!(watch.feed(start + 1400, CLOCK), Step::Wait);
    let mut now = 1400;
    let step = loop {
        now += 100;
        match watch.feed(start + now, CLOCK) {
            Step::Wait => {}
            step => break step,
        }
    };
    assert_eq!(
        (step, now),
        (Step::Arrived, 1400 + u64::from(ARRIVAL_STABLE_MS))
    );
    // A gap of exactly `GAP_MAX_MS` keeps it.
    let mut watch = Watch::new(CLOCK, start);
    assert_eq!(watch.feed(start, CLOCK), Step::Wait);
    assert_eq!(watch.feed(start + 500, CLOCK), Step::Wait);
    assert_eq!(watch.feed(start + 1000, CLOCK), Step::Wait);
    assert_eq!(watch.feed(start + 1300, CLOCK), Step::Arrived);
}

#[test]
fn a_busy_lock_neither_fails_nor_lengthens_a_watch_without_end() {
    // Samples 4 s apart (an ioctl holds the node lock): each counts as one pass, so 8 s of
    // real time is not a failed move; the watch still ends at `WATCH_LIMIT_MS`.
    let start = 7u64;
    let mut watch = Watch::new(CLOCK, start);
    let mut now = 0;
    let step = loop {
        match watch.feed(start + now, 2_151_000) {
            Step::Wait => now += 4000,
            step => break step,
        }
    };
    assert_eq!((step, now), (Step::NotArrived, u64::from(WATCH_LIMIT_MS)));
    // Busy then free: the counted time goes on from where it was.
    let mut watch = Watch::new(CLOCK, start);
    assert_eq!(watch.feed(start, 2_151_000), Step::Wait);
    assert_eq!(watch.feed(start + 5000, 2_151_000), Step::Wait);
    let mut now = 5000;
    let step = loop {
        now += 100;
        match watch.feed(start + now, 2_151_000) {
            Step::Wait => {}
            step => break step,
        }
    };
    // 100 (the gap counted as one pass) + 79 passes of 100 = 8000.
    assert_eq!((step, now), (Step::NotArrived, 5000 + 7900));
}

#[test]
fn a_sample_is_due_every_arrival_gap() {
    let mut watch = Watch::new(CLOCK, 100);
    assert!(watch.due(100));
    watch.feed(100, CLOCK);
    assert!(!watch.due(199));
    assert!(watch.due(200));
    // The 1 % range of the notes.
    watch.feed(200, CLOCK + 20_000);
    watch.feed(300, CLOCK + 30_000);
    let [at, khz, samples, low, high] = watch.notes();
    assert_eq!(
        (at, khz, samples, low, high),
        (u32::MAX, CLOCK + 30_000, 3, CLOCK, CLOCK + 20_000)
    );
    let mut watch = Watch::new(CLOCK, 0);
    watch.feed(0, 1_000_000);
    assert_eq!(watch.notes()[3..], [0, 0]);
}

fn leg(from: usize, to: usize) -> LimitLeg {
    LimitLeg {
        leg: Leg::Limit,
        from,
        to,
        ceiling: 49,
        limit: Some(2_227_000),
        idle: false,
    }
}

fn after(rung: Option<usize>, code: u32, then: Then) -> AfterLeg {
    AfterLeg { rung, code, then }
}

#[test]
fn every_limit_move_outcome_is_still_reached() {
    let (up, down) = (leg(37, 49), leg(49, 37));
    // 0: arrived.
    assert_eq!(
        after_leg(up, LegEnd::Arrived),
        after(Some(49), 0, Then::ArrivedUp)
    );
    assert_eq!(
        after_leg(down, LegEnd::Arrived),
        after(Some(37), 0, Then::Hold)
    );
    // 1: sent, not arrived: the way back, up or down.
    let not_arrived = LegEnd::Sent(Outcome::NotArrived);
    assert_eq!(after_leg(up, not_arrived), after(Some(49), 1, Then::Back));
    assert_eq!(after_leg(down, not_arrived), after(Some(37), 1, Then::Back));
    // 2: rails: the way back up, the failure path down (its voltage request was sent).
    let rails = LegEnd::Sent(Outcome::Rails);
    assert_eq!(after_leg(up, rails), after(Some(49), 2, Then::Back));
    assert_eq!(after_leg(down, rails), after(Some(37), 2, Then::Release));
    // 3: refused unsent.
    assert_eq!(after_leg(up, LegEnd::NotSent), after(None, 3, Then::Block));
    // 4: an error; a latched guard is left to the tick.
    let error = |tripped| LegEnd::Error { tripped };
    assert_eq!(after_leg(up, error(false)), after(None, 4, Then::Release));
    assert_eq!(after_leg(down, error(true)), after(None, 4, Then::Tripped));
}

#[test]
fn the_way_back_is_still_reached_and_ends_as_before() {
    let back = leg(37, 49).back();
    assert_eq!(back.rungs(), (49, 37));
    assert_eq!(leg(37, 49).rungs(), (37, 49));
    assert_eq!(
        after_leg(back, LegEnd::Arrived),
        after(Some(37), 0, Then::BackHeld)
    );
    let failed = |outcome| after_leg(back, LegEnd::Sent(outcome));
    assert_eq!(
        failed(Outcome::NotArrived),
        after(Some(37), 1, Then::Release)
    );
    assert_eq!(failed(Outcome::Rails), after(Some(37), 2, Then::Release));
    // Nothing of the way back set: the card is still at the failed rung.
    assert_eq!(
        after_leg(back, LegEnd::NotSent),
        after(Some(49), 3, Then::Release)
    );
    let error = LegEnd::Error { tripped: false };
    assert_eq!(after_leg(back, error), after(None, 4, Then::Release));
    // The idle drop's way back (down from 49 to 0, back up to 49).
    let idle = LimitLeg {
        idle: true,
        ..leg(49, 0)
    };
    assert_eq!(
        after_leg(idle, LegEnd::Sent(Outcome::NotArrived)).then,
        Then::Back
    );
    assert_eq!(
        after_leg(idle.back(), LegEnd::Arrived),
        after(Some(49), 0, Then::BackHeld)
    );
}

/// One card's hold as the kernel runs it, reduced to the rungs: the tick's work
/// (`tick_work`), the target (`target_limit`, `target_rung`), a move begun when the target is
/// not the rung held, its watch fed by `counter`, and its end (`after_leg`, the way back).
struct Card<'a> {
    plan: &'a Plan,
    rung: usize,
    limit: Option<u32>,
    idle: bool,
    moving: Option<(LimitLeg, Watch)>,
    /// (leg, code) of every leg that ended, in order.
    ended: Vec<(Leg, usize, usize, u32)>,
    released: bool,
}

impl<'a> Card<'a> {
    fn new(plan: &'a Plan) -> Self {
        Self {
            plan,
            rung: plan.top,
            limit: None,
            idle: false,
            moving: None,
            ended: Vec::new(),
            released: false,
        }
    }

    fn target(&self) -> usize {
        let idle_khz = self.plan.rungs[0].clocks[0];
        let target = target_limit(self.limit, self.idle, idle_khz);
        target_rung(self.plan.rungs, self.plan.top, target, self.idle)
    }

    fn begin(&mut self, leg: LimitLeg, now: u64) {
        let (_, to) = leg.rungs();
        self.moving = Some((leg, Watch::new(self.plan.rungs[to].clocks[0], now)));
    }

    fn end(&mut self, leg: LimitLeg, end: LegEnd, now: u64) {
        let after = after_leg(leg, end);
        if let Some(rung) = after.rung {
            self.rung = rung;
        }
        let (from, to) = leg.rungs();
        self.ended.push((leg.leg, from, to, after.code));
        match after.then {
            Then::Back => self.begin(leg.back(), now),
            Then::Release | Then::Tripped => self.released = true,
            _ => {}
        }
    }

    /// One tick at `now`; `counter` gives the GPC counter of a rung's clock at a time.
    fn tick(&mut self, now: u64, counter: &dyn Fn(u32, u64) -> u32) {
        let work = tick_work(self.moving.is_some());
        if work.sample {
            let (leg, mut watch) = self.moving.take().unwrap();
            let (_, to) = leg.rungs();
            if !watch.due(now) {
                self.moving = Some((leg, watch));
                return;
            }
            match watch.feed(now, counter(self.plan.rungs[to].clocks[0], now)) {
                Step::Wait => {
                    self.moving = Some((leg, watch));
                    return;
                }
                Step::Arrived => self.end(leg, LegEnd::Arrived, now),
                Step::NotArrived => self.end(leg, LegEnd::Sent(Outcome::NotArrived), now),
            }
            if self.moving.is_some() || self.released {
                return;
            }
        }
        // The hold's own work, at once after a watch that ended in this tick.
        let to = self.target();
        if to != self.rung {
            let leg = LimitLeg {
                leg: Leg::Limit,
                from: self.rung,
                to,
                ceiling: self.plan.top,
                limit: self.limit,
                idle: self.idle,
            };
            self.begin(leg, now);
        }
    }

    /// Teardown during a watch: the watch goes on to its end (every 100 ms), then the walk
    /// down starts from the rung the card is taken to be at.
    fn settle(&mut self, mut now: u64, counter: &dyn Fn(u32, u64) -> u32) -> usize {
        while let Some((leg, mut watch)) = self.moving.take() {
            let (_, to) = leg.rungs();
            match watch.feed(now, counter(self.plan.rungs[to].clocks[0], now)) {
                Step::Wait => self.moving = Some((leg, watch)),
                Step::Arrived => self.end(leg, LegEnd::Arrived, now),
                Step::NotArrived => self.end(leg, LegEnd::Sent(Outcome::NotArrived), now),
            }
            now += 100;
        }
        self.rung
    }
}

#[test]
fn a_limit_change_during_a_watch_is_taken_up_after_it() {
    let plan = card_plan(0x0a);
    let mut card = Card::new(&plan);
    let counter = |clock: u32, _now: u64| clock;
    let rung_khz = |rung: usize| plan.rungs[rung].clocks[0];
    // -ac to rung 37: a move begins.
    card.limit = Some(rung_khz(37));
    card.tick(0, &counter);
    let (leg, _) = card.moving.unwrap();
    assert_eq!((leg.leg, leg.from, leg.to), (Leg::Limit, plan.top, 37));
    // Meanwhile the limit changes to rung 30: no second move while the first is watched.
    card.limit = Some(rung_khz(30));
    let mut now = 100;
    while card.ended.is_empty() {
        card.tick(now, &counter);
        if card.ended.is_empty() {
            assert_eq!(card.moving.unwrap().0.to, 37);
            assert_eq!(card.rung, plan.top);
        }
        now += 100;
    }
    // The tick in which the watch arrived begins the move to 30 at once.
    assert_eq!(card.ended, [(Leg::Limit, plan.top, 37, 0)]);
    assert_eq!(card.rung, 37);
    let (leg, _) = card.moving.unwrap();
    assert_eq!((leg.from, leg.to, leg.limit), (37, 30, Some(rung_khz(30))));
}

#[test]
fn an_idle_or_wake_change_during_a_watch_is_taken_up_after_it() {
    let plan = card_plan(0x09);
    let counter = |clock: u32, _now: u64| clock;
    // Idle drop under way, work comes back during its watch: the card first arrives at rung
    // 0, then goes back up to the top at once.
    let mut card = Card::new(&plan);
    card.idle = true;
    card.tick(0, &counter);
    // Rung 0 is open loop: its watch ends at the first sample.
    card.idle = false;
    card.tick(100, &counter);
    assert_eq!(card.ended, [(Leg::Limit, plan.top, 0, 0)]);
    let (leg, _) = card.moving.unwrap();
    assert_eq!((leg.from, leg.to, leg.idle), (0, plan.top, false));
    // Idle comes during the move up's watch: the drop waits for the arrival.
    card.idle = true;
    let mut now = 200;
    while card.ended.len() < 2 {
        card.tick(now, &counter);
        now += 100;
    }
    assert_eq!(card.ended[1], (Leg::Limit, 0, plan.top, 0));
    let (leg, _) = card.moving.unwrap();
    assert_eq!((leg.from, leg.to, leg.idle), (plan.top, 0, true));
}

#[test]
fn a_failed_watch_takes_the_way_back_across_wakes() {
    let plan = card_plan(0x0a);
    let mut card = Card::new(&plan);
    card.rung = 30;
    // The counter never reaches rung 37's clock; any other clock arrives.
    let target = plan.rungs[37].clocks[0];
    let counter = move |clock: u32, _now: u64| {
        if clock == target {
            clock - 30_000
        } else {
            clock
        }
    };
    card.limit = Some(target);
    let mut now = 0;
    while card.ended.len() < 2 {
        card.tick(now, &counter);
        now += 100;
    }
    assert_eq!(
        card.ended,
        [(Leg::Limit, 30, 37, 1), (Leg::Back, 37, 30, 0)]
    );
    assert_eq!(card.rung, 30);
    assert!(!card.released);
    // The failed move ended at the deadline (8000), the way back 1.3 s after its first sample.
    assert_eq!(now, 8100 + u64::from(ARRIVAL_STABLE_MS) + 100);
}

#[test]
fn the_hold_end_during_a_watch_is_clean() {
    let plan = card_plan(0x0a);
    let counter = |clock: u32, _now: u64| clock;
    // Teardown in the middle of a move up's watch: the move ends first (arrived), the walk
    // down starts from the rung it reached.
    let mut card = Card::new(&plan);
    card.rung = 30;
    card.limit = Some(plan.rungs[37].clocks[0]);
    card.tick(0, &counter);
    card.tick(100, &counter);
    assert!(card.moving.is_some());
    assert_eq!(card.settle(200, &counter), 37);
    assert_eq!(card.ended, [(Leg::Limit, 30, 37, 0)]);
    assert!(card.moving.is_none());
    // Teardown during a watch that fails: the way back runs to its end too, and the walk down
    // starts from the rung held before.
    let target = plan.rungs[37].clocks[0];
    let never = move |clock: u32, _now: u64| {
        if clock == target {
            clock - 30_000
        } else {
            clock
        }
    };
    let mut card = Card::new(&plan);
    card.rung = 30;
    card.limit = Some(target);
    card.tick(0, &never);
    assert_eq!(card.settle(100, &never), 30);
    assert_eq!(
        card.ended,
        [(Leg::Limit, 30, 37, 1), (Leg::Back, 37, 30, 0)]
    );
    assert!(card.moving.is_none() && !card.released);
}

#[test]
fn two_cards_watch_at_the_same_time() {
    let (plan_0a, plan_09) = (card_plan(0x0a), card_plan(0x09));
    let counter = |clock: u32, _now: u64| clock;
    let (mut a, mut b) = (Card::new(&plan_0a), Card::new(&plan_09));
    (a.rung, b.rung) = (0, 0);
    a.tick(0, &counter);
    b.tick(10, &counter);
    let mut now = 100;
    let mut both = 0;
    while a.ended.is_empty() || b.ended.is_empty() {
        a.tick(now, &counter);
        b.tick(now + 10, &counter);
        both += u32::from(a.moving.is_some() && b.moving.is_some());
        now += 100;
    }
    assert!(both >= 12);
    assert_eq!((a.rung, b.rung), (plan_0a.top, plan_09.top));
}

#[test]
fn a_failed_watch_counts_what_kept_it_from_arriving() {
    let start = 900u64;
    // Nothing yet.
    let watch = Watch::new(CLOCK, start);
    assert_eq!(watch.watch_notes(), [0, 0, 0, 0]);
    // The 1113 MHz miss as the notes showed it: on target, with windows 0.25 % low, one
    // reading of 0 (no reading, not counted), and one 800 ms gap of a busy lock.
    let mut watch = Watch::new(CLOCK, start);
    let samples = [
        (3, CLOCK + 495),
        (110, CLOCK + 495),
        (220, 2_221_320),
        (330, 0),
        (440, CLOCK + 495),
        (1240, 2_221_320),
        (1350, CLOCK + 495),
        (1460, 1_000_000),
    ];
    for (now, khz) in samples {
        assert_eq!(watch.feed(start + now, khz), Step::Wait);
    }
    // 2 at 2221320 and the one far below; 800 ms gap from 440 to 1240.
    assert_eq!(watch.watch_notes(), [3, 1_000_000, 1, 800]);
    let [_, _, count, low, high] = watch.notes();
    assert_eq!((count, low, high), (8, 2_221_320, CLOCK + 495));
    // The edge of 0.2 % is inside; a gap of exactly `GAP_MAX_MS` is not counted.
    let edge = CLOCK - CLOCK / 500;
    let mut watch = Watch::new(CLOCK, start);
    watch.feed(start + GAP_MAX_MS as u64, edge);
    watch.feed(start + 2 * GAP_MAX_MS as u64 + 1, edge - 1);
    assert_eq!(watch.watch_notes(), [1, edge - 1, 1, GAP_MAX_MS + 1]);
    // The never-arriving shape of the one-piece test: every sample off, no gaps.
    let mut watch = Watch::new(CLOCK, start);
    let mut now = 3;
    while watch.feed(start + now, 2_151_000) == Step::Wait {
        now += 100;
    }
    assert_eq!(watch.watch_notes(), [81, 2_151_000, 0, 100]);
}

#[test]
fn the_watch_fits_in_64_bytes() {
    assert!(core::mem::size_of::<Watch>() <= 64);
    assert!(core::mem::size_of::<LimitLeg>() <= 64);
}

#[test]
fn only_the_watch_runs_while_a_move_is_watched() {
    assert_eq!(
        tick_work(true),
        TickWork {
            sample: true,
            hold: false
        }
    );
    assert_eq!(
        tick_work(false),
        TickWork {
            sample: false,
            hold: true
        }
    );
}

#[test]
fn a_move_up_held_low_holds_the_rung_without_the_way_back() {
    let up = leg(45, 46);
    assert_eq!(
        after_leg(up, LegEnd::HeldLow),
        after(Some(46), HELD_LOW_CODE, Then::HeldLow)
    );
    // Never the way back, never the failure path, never `ArrivedUp` (the count stays).
    assert_ne!(after_leg(up, LegEnd::HeldLow).then, Then::ArrivedUp);
}

/// Card 09 on the cards (2026-12-06 11:12, a CUDA context made and freed about once a second):
/// a move up from idle to rung 0x2e (2657000 kHz) got 4 samples in 34 s, every one after the
/// first on target, 3 gaps, the longest 18221 ms. It ended not arrived at `WATCH_LIMIT_MS`, went
/// the way back and lowered the ceiling. By the samples seen it had arrived.
#[test]
fn a_starved_watch_on_target_arrives_with_gaps() {
    const TARGET: u32 = 0x0028_8ae8;
    assert_eq!(TARGET, 2_657_000);
    let start = 40_000u64;
    let samples = [
        (3u64, 0x0007_6976u32),
        (8_000, 0x0028_8e0e),
        (15_943, 0x0028_8e12),
        (34_164, 0x0028_8e15),
    ];
    let feed = |samples: &[(u64, u32)]| {
        let mut watch = Watch::new(TARGET, start);
        let mut last = Step::Wait;
        for &(now, khz) in samples {
            assert_eq!(last, Step::Wait);
            last = watch.feed(start + now, khz);
        }
        (last, watch)
    };
    let (step, watch) = feed(&samples);
    assert_eq!(step, Step::Arrived);
    assert!(watch.gapped());
    let [at, last, count, low, high] = watch.notes();
    assert_eq!(
        (at, last, count, low, high),
        (34_164, 0x0028_8e15, 4, 0x0028_8e0e, 0x0028_8e15)
    );
    assert_eq!(watch.gap_notes(), [34_164 - 8_000, 3, 18_221]);
    assert_eq!(watch.watch_notes(), [1, 0x0007_6976, 3, 18_221]);
    // Only the last sample on target: no evidence, not arrived (as before).
    let mut one = samples;
    one[1].1 = 0x0007_6976;
    one[2].1 = 0x0007_6976;
    let (step, watch) = feed(&one);
    assert_eq!(step, Step::NotArrived);
    assert!(!watch.gapped());
    // Two on target but the last one off target: not arrived.
    let mut off = samples;
    off[3].1 = 2_640_000;
    assert_eq!(feed(&off).0, Step::NotArrived);
    // A sample without a reading after the run: not arrived.
    let mut zero = samples;
    zero[3].1 = 0;
    assert_eq!(feed(&zero).0, Step::NotArrived);
    // Two on target less than `ARRIVAL_STABLE_MS` apart at the very end: not arrived.
    let close = [
        (3u64, 0x0007_6976u32),
        (15_943, 0x0007_6976),
        (31_000, 0x0028_8e12),
        (31_000 + u64::from(ARRIVAL_STABLE_MS) - 1, 0x0028_8e15),
    ];
    assert_eq!(feed(&close).0, Step::NotArrived);
    let mut far = close;
    far[3].0 += 1;
    assert_eq!(feed(&far).0, Step::Arrived);
}

/// Without gaps the end of a watch is judged as before: `Arrival` alone.
#[test]
fn a_watch_without_gaps_is_judged_as_before() {
    let start = 5u64;
    let mut watch = Watch::new(CLOCK, start);
    // On target, but each window flips outside 0.2 % just before 1.3 s: never arrives.
    let mut now = 0u64;
    let step = loop {
        let khz = if (now / 100) % 12 == 11 {
            CLOCK - 10_000
        } else {
            CLOCK
        };
        match watch.feed(start + now, khz) {
            Step::Wait => now += 100,
            step => break step,
        }
    };
    assert_eq!(step, Step::NotArrived);
    assert!(!watch.gapped());
}

/// A rung 0 that was recorded but never seen does not count as the end of the way down.
#[test]
fn only_an_arrival_makes_rung_0_a_clean_end() {
    let error = LegEnd::Error { tripped: false };
    let missed = LegEnd::Sent(Outcome::NotArrived);
    let rails = LegEnd::Sent(Outcome::Rails);
    // The legs of one hold in order, from a rung that was reached: (rung, clean from there).
    let end = |from: usize, to: usize, ends: &[(Leg, LegEnd)]| {
        let limit = LimitLeg {
            leg: Leg::Limit,
            from,
            to,
            ceiling: 49,
            limit: None,
            idle: true,
        };
        let (mut rung, mut known) = (from, true);
        for &(leg, end) in ends {
            rung = after_leg(LimitLeg { leg, ..limit }, end)
                .rung
                .unwrap_or(rung);
            known = end.rung_known(known);
        }
        (rung, way_down_clean(rung, known))
    };
    let (drop, back) = (Leg::Limit, Leg::Back);
    // The idle drop arrived, or was refused with the card at a higher rung: as before.
    assert_eq!(end(46, 0, &[(drop, LegEnd::Arrived)]), (0, true));
    assert_eq!(end(46, 0, &[(drop, LegEnd::NotSent)]), (46, true));
    // The drop to rung 0 missed and the way back was not sent: the card is taken to be at rung
    // 0, its clock may still be the higher one.
    assert_eq!(
        end(46, 0, &[(drop, missed), (back, LegEnd::NotSent)]),
        (0, false)
    );
    assert_eq!(end(46, 0, &[(drop, rails)]), (0, false));
    assert_eq!(
        end(46, 0, &[(drop, missed), (back, LegEnd::Arrived)]),
        (46, true)
    );
    // A move up from rung 0: the way back missed, or an error with part of the move set.
    assert_eq!(end(0, 46, &[(drop, missed), (back, missed)]), (0, false));
    assert_eq!(
        end(0, 46, &[(drop, missed), (back, LegEnd::Arrived)]),
        (0, true)
    );
    assert_eq!(end(0, 46, &[(drop, error)]), (0, false));
    assert_eq!(end(0, 46, &[(drop, LegEnd::NotSent)]), (0, true));
    // Above rung 0 the moves down decide.
    assert!(way_down_clean(46, false));
}
