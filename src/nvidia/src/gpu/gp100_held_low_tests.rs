extern crate std;

use super::*;
use crate::gpu::gp100_ladder::{self, PlanTop};

fn plan_0a() -> gp100_ladder::Plan {
    gp100_ladder::plan(0, 0x0a, 0, 0, PlanTop::Stock).unwrap()
}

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
