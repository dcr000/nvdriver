extern crate std;

use super::*;
use crate::gpu::gp100_ladder::{self, plan_window, Plan, PlanTop, Reason};
use crate::gpu::gp100_operating_point::{window_caps, Order, Point, RAILS};
use std::{vec, vec::Vec};

const BOOT_0A: [u32; RAILS] = [687_500, 693_750];
const BOOT_09: [u32; RAILS] = [718_750, 725_000];

fn card_plan(bus: u8) -> Plan {
    gp100_ladder::plan(0, bus, 0, 0, PlanTop::Stock).unwrap()
}

fn caps(plan: &Plan, boot_uv: [u32; RAILS]) -> [u32; RAILS] {
    let (duty, code) = plan_window(plan, boot_uv, 160, 0, 0);
    window_caps(code, duty, 160)
}

fn u16_at(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([bytes[offset], bytes[offset + 1]])
}

fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}

/// What nvidia-smi sends for `-ac 715,<MHz>`: the frequency list's value whose half is the MHz.
fn sent_for(mhz: u32) -> u16 {
    *FREQUENCIES
        .iter()
        .find(|&&mhz2| u32::from(mhz2) / 2 == mhz)
        .unwrap()
}

#[test]
fn the_control_carries_the_clock_asked_for() {
    let mut control = vec![0xa5u8; CONTROL_BYTES];
    assert!(vpstates_control(&mut control, DEFAULT_MHZ2));
    assert_eq!((u32_at(&control, 0), u32_at(&control, 4)), (VERSION, MASK));
    assert_eq!(u32_at(&control, 8), 0);
    // Vpstate 0: GPC 2379 / 2379, memory 715 / 715 (slot 3).
    assert_eq!(u16_at(&control, CONTROL_HEADER), 0x0303);
    assert_eq!(u16_at(&control, APP_CLOCK_OFFSET), 2379);
    assert_eq!(u16_at(&control, APP_CLOCK_OFFSET + 2), 2379);
    assert_eq!(u16_at(&control, CONTROL_HEADER + SLOT_BASE + 12), 715);
    // Vpstate 2 at 2657, vpstate 5's second slot 1544 / 1088, nothing after vpstate 6.
    assert_eq!(
        u16_at(&control, CONTROL_HEADER + 2 * CONTROL_STRIDE + SLOT_BASE),
        2657
    );
    let five = CONTROL_HEADER + 5 * CONTROL_STRIDE + SLOT_BASE + 4;
    assert_eq!(
        (u16_at(&control, five), u16_at(&control, five + 2)),
        (1544, 1088)
    );
    assert!(control[CONTROL_HEADER + VPSTATES * CONTROL_STRIDE..]
        .iter()
        .all(|&b| b == 0));
    // `-ac 715,1113` writes 2227 there; the set reads it back, nothing else differs.
    let mut asked = control.clone();
    assert!(vpstates_control(&mut asked, 2227));
    assert_eq!(read_set(&asked), Ok(2227));
    let differ: Vec<usize> = (0..CONTROL_BYTES)
        .filter(|&i| asked[i] != control[i])
        .collect();
    assert_eq!(differ, vec![APP_CLOCK_OFFSET, APP_CLOCK_OFFSET + 1]);
    assert_eq!(read_set(&control), Ok(DEFAULT_MHZ2));
    // Too short for seven entries: refused, the buffer untouched.
    let mut short = vec![1u8; CONTROL_HEADER + 6 * CONTROL_STRIDE];
    assert!(!vpstates_control(&mut short, 2227));
    assert!(short.iter().all(|&b| b == 1));
}

#[test]
fn set_refusals() {
    let mut control = vec![0u8; CONTROL_BYTES];
    assert!(vpstates_control(&mut control, 2227));
    assert_eq!(
        read_set(&control[..CONTROL_HEADER + CONTROL_STRIDE - 1]),
        Err(SetRefused::Short)
    );
    let mut no_zero = control.clone();
    no_zero[4] = 0x7e;
    assert_eq!(read_set(&no_zero), Err(SetRefused::NoVpstate0));
    let mut zero = control.clone();
    zero[APP_CLOCK_OFFSET] = 0;
    zero[APP_CLOCK_OFFSET + 1] = 0;
    assert_eq!(read_set(&zero), Err(SetRefused::Zero));
    // Only values of the frequency list: every listed one is taken, a value between two
    // listed ones is refused.
    for &listed in FREQUENCIES.iter() {
        let mut asked = control.clone();
        asked[APP_CLOCK_OFFSET..APP_CLOCK_OFFSET + 2].copy_from_slice(&listed.to_le_bytes());
        assert_eq!(read_set(&asked), Ok(listed));
    }
    for unlisted in [2226u16, 2228, 1112, 49, 3823, u16::MAX] {
        let mut asked = control.clone();
        asked[APP_CLOCK_OFFSET..APP_CLOCK_OFFSET + 2].copy_from_slice(&unlisted.to_le_bytes());
        assert_eq!(read_set(&asked), Err(SetRefused::NotListed));
    }
    // The enable: byte 0 of three.
    assert_eq!(read_enable(&[1, 1, 0]), Some(true));
    assert_eq!(read_enable(&[0, 1, 0]), Some(false));
    assert_eq!(read_enable(&[1, 1]), None);
}

#[test]
fn the_info_layout() {
    let info_gp100 = crate::rmapi::nvml_ctrl::perf_vpstates_info_gp100;
    let mut info = vec![0x5au8; INFO_BYTES];
    assert_eq!(info_gp100(&mut info), crate::rmapi::status::OK);
    assert_eq!((u32_at(&info, 0), u32_at(&info, 4)), (VERSION, MASK));
    assert_eq!((u32_at(&info, 0x24), u32_at(&info, 0x28)), (0x30, 0x0a));
    // The named-vpstate index bytes 0x38..0x3f: ff ff 04 06 01 00 02 03.
    assert_eq!(&info[0x38..0x40], &[0xff, 0xff, 4, 6, 1, 0, 2, 3]);
    // Vpstate 0: four times 2379, slot 3 four times 715.
    for k in 0..4 {
        assert_eq!(u16_at(&info, INFO_HEADER + SLOT_BASE + 2 * k), 2379);
        assert_eq!(u16_at(&info, INFO_HEADER + SLOT_BASE + 24 + 2 * k), 715);
    }
    // Vpstate 6, slot 5: 1296.
    assert_eq!(
        u16_at(&info, INFO_HEADER + 6 * INFO_STRIDE + SLOT_BASE + 40),
        1296
    );
    assert!(info[INFO_HEADER + VPSTATES * INFO_STRIDE..]
        .iter()
        .all(|&b| b == 0));
    assert_ne!(info_gp100(&mut [0u8; 64]), crate::rmapi::status::OK);
}

#[test]
fn the_frequency_list() {
    let mut list = vec![0xffu8; FREQUENCY_BYTES];
    assert!(frequency_list(&mut list));
    assert_eq!(u32_at(&list, 0), 0x0096_0000);
    assert_eq!(u32_at(&list, 4), 50);
    assert_eq!(u32_at(&list, 4 + 4 * 149), 3822);
    assert!(list[4 + 4 * 150..].iter().all(|&b| b == 0));
    // Ascending; the default and the plan's top are in it.
    assert!(FREQUENCIES.windows(2).all(|pair| pair[0] < pair[1]));
    assert!(FREQUENCIES.contains(&DEFAULT_MHZ2));
    assert!(FREQUENCIES.contains(&2657));
    // The seven quiet-mode limits are offered, as nvidia-smi sent 2227 for 1113.
    let sent: Vec<u16> = [1113, 1063, 1025, 999, 949, 898, 797]
        .map(sent_for)
        .to_vec();
    assert_eq!(sent, vec![2227, 2126, 2050, 1999, 1898, 1797, 1594]);
    assert!(!frequency_list(&mut [0u8; 100]));
}

#[test]
fn the_limit_in_force() {
    assert_eq!(AppClock::default(), AppClock::DEFAULT);
    assert_eq!(AppClock::DEFAULT.limit_khz(), None);
    let asked = AppClock {
        requested_mhz2: 2227,
        enabled: true,
    };
    assert_eq!(asked.limit_khz(), Some(2_227_000));
    // `-rac`: 2379 and not enabled.
    let reset = AppClock {
        requested_mhz2: DEFAULT_MHZ2,
        enabled: false,
    };
    assert_eq!(reset.limit_khz(), None);
    assert_eq!(shown_khz(2_657_000), 1_328_500);
}

/// The rung each quiet-mode limit holds on each card (GPC clock in kHz, doubled).
#[test]
fn quiet_mode_limits_per_card() {
    let limits = [1113, 1063, 1025, 999, 949, 898, 797];
    let held = |plan: &Plan| -> Vec<u32> {
        limits
            .iter()
            .map(|&mhz| {
                let khz = u32::from(sent_for(mhz)) * 1000;
                plan.rungs[limit_rung(plan.rungs, plan.aim(), Some(khz))].clocks[0]
            })
            .collect()
    };
    let (a, b) = (card_plan(0x0a), card_plan(0x09));
    assert_eq!(
        held(&a),
        vec![2_227_000, 2_126_000, 2_050_000, 1_999_000, 1_898_000, 1_797_000, 1_569_000]
    );
    // Card 09 has no recorded point at 2227000 or 1594000: the next lower ones.
    assert_eq!(
        held(&b),
        vec![2_176_000, 2_126_000, 2_050_000, 1_999_000, 1_898_000, 1_797_000, 1_518_000]
    );
    for plan in [a, b] {
        let rung = |limit| limit_rung(plan.rungs, plan.aim(), limit);
        // No limit: the plan's own rung; the default and the top as limits.
        assert_eq!(rung(None), plan.aim());
        assert_eq!(plan.rungs[rung(Some(2_379_000))].clocks[0], 2_379_000);
        assert_eq!(rung(Some(2_657_000)), plan.aim());
        assert_eq!(rung(Some(u32::MAX)), plan.aim());
        // Below the lowest point: rung 0.
        assert_eq!(rung(Some(50_000)), 0);
        assert_eq!(rung(Some(810_000)), 0);
        // Never above the ceiling (stage 1 held after a failed stage 2).
        assert_eq!(limit_rung(plan.rungs, plan.top, None), plan.top);
        assert_eq!(limit_rung(plan.rungs, plan.top, Some(2_657_000)), plan.top);
        assert_eq!(limit_rung(plan.rungs, 1000, None), plan.rungs.len() - 1);
        // Every limit gives a rung at or below it, and the highest such.
        for &mhz2 in &FREQUENCIES {
            let khz = u32::from(mhz2) * 1000;
            let at = rung(Some(khz));
            assert!(at <= plan.aim());
            if at > 0 {
                assert!(plan.rungs[at].clocks[0] <= khz);
            }
            if at < plan.aim() {
                assert!(plan.rungs[at + 1].clocks[0] > khz);
            }
        }
    }
    assert_eq!(limit_rung(&[], 0, Some(1)), 0);
}

/// Every rung a limit can pick passes the plan's checks from the plan's rung and back, and
/// between any two of them: down with the clocks first, up with the voltage first, never past
/// the outer limit or the guard window, never below stock.
#[test]
fn every_limit_move_passes_the_plans_checks() {
    for (plan, boot_uv) in [(card_plan(0x0a), BOOT_0A), (card_plan(0x09), BOOT_09)] {
        let cap = caps(&plan, boot_uv);
        let ceiling = plan.aim();
        let at = |rung: usize| plan.point(rung).unwrap();
        for to in 0..ceiling {
            let (down, order) = plan
                .check_limit_jump(ceiling, to, ceiling, &at(ceiling), cap)
                .unwrap();
            assert_eq!(down, at(to));
            assert_eq!(order, Order::ClockFirst);
            let (up, order) = plan
                .check_limit_jump(to, ceiling, ceiling, &down, cap)
                .unwrap();
            assert_eq!(up, at(ceiling));
            assert_eq!(order, Order::VoltageFirst);
            for rail in 0..RAILS {
                assert!(down.rails[rail].target_uv <= plan.outer_uv.min(cap[rail]));
                assert!(down.rails[rail].target_uv >= plan.rungs[to].stock_uv[rail]);
            }
        }
        // Between the quiet-mode rungs, both ways; and the teardown's way down from each.
        for from in 1..ceiling {
            for to in [0, from - 1, (from + 1).min(ceiling)] {
                if to == from {
                    continue;
                }
                let (point, order) = plan
                    .check_limit_jump(from, to, ceiling, &at(from), cap)
                    .unwrap();
                assert_eq!(point, at(to));
                let (old, new) = (targets(at(from)), targets(at(to)));
                let rises = (0..RAILS).any(|rail| new[rail] > old[rail]);
                let falls = (0..RAILS).any(|rail| new[rail] < old[rail]);
                assert!(!(rises && falls));
                let expected = if rises || (!falls && to > from) {
                    Order::VoltageFirst
                } else {
                    Order::ClockFirst
                };
                assert_eq!(order, expected, "{from} -> {to}");
            }
        }
    }
}

fn targets(point: Point) -> [u32; RAILS] {
    point.rails.map(|rail| rail.target_uv)
}

#[test]
fn limit_move_refusals() {
    let plan = card_plan(0x0a);
    let cap = caps(&plan, BOOT_0A);
    let ceiling = plan.aim();
    let at = |rung: usize| plan.point(rung).unwrap();
    let code = |result: Result<(Point, Order), gp100_ladder::Refused>| {
        result.map_or_else(|refused| refused.code(), |_| 0)
    };
    // Above the ceiling, a ceiling above the aim, no move.
    assert_eq!(code(plan.check_limit_jump(10, 20, 15, &at(10), cap)), 0x300);
    assert_eq!(code(plan.check_limit_jump(20, 10, 15, &at(20), cap)), 0x300);
    assert_eq!(
        code(plan.check_limit_jump(10, 10, ceiling, &at(10), cap)),
        0x300
    );
    let past = plan.rungs.len();
    assert_eq!(code(plan.check_limit_jump(0, 1, past, &at(0), cap)), 0x300);
    // Stage 1 only: stage 2's rung is out of reach.
    let one_only = Plan { high: None, ..plan };
    assert_eq!(
        code(one_only.check_limit_jump(plan.top, 49, 49, &at(plan.top), cap)),
        0x300
    );
    // The window one step short of the target refuses the move up.
    let short = targets(at(ceiling)).map(|uv| uv - 6_250);
    assert_eq!(
        plan.check_limit_jump(40, ceiling, ceiling, &at(40), short)
            .map_err(|r| r.reason),
        Err(Reason::AboveCap)
    );
    // Direction: down must not raise a target, up must not lower one.
    let high = Point {
        rails: at(ceiling).rails,
        clocks: at(30).clocks,
    };
    assert_eq!(
        plan.check_limit_jump(30, 40, ceiling, &high, cap)
            .map_err(|r| r.reason),
        Err(Reason::WrongDirection)
    );
    // No outer limit, a margin out of range.
    let none = Plan {
        outer_uv: 0,
        ..plan
    };
    assert_eq!(
        code(none.check_limit_jump(ceiling, 30, ceiling, &at(ceiling), cap)),
        0xc00
    );
    let wide = Plan {
        margin_uv: 4 * 6_250,
        ..plan
    };
    assert_eq!(
        code(wide.check_limit_jump(ceiling, 30, ceiling, &at(ceiling), cap)),
        0xb00
    );
    // The plan's own rungs are its stops; a quiet-mode rung is not.
    assert!(plan.is_stop(0) && plan.is_stop(plan.top) && plan.is_stop(49));
    assert!(!plan.is_stop(37));
}

/// A failed move up goes back to the rung held before; a failed move down walks down.
#[test]
fn a_failed_limit_move_goes_back_unless_its_voltage_was_sent() {
    use crate::gpu::gp100_ladder::{hold_after_fallback as hold, Outcome};
    use AfterLimitMove::{Back, Hold, Release, Stay};
    let after = |from, to, outcome| after_limit_move(from, to, outcome);
    for (from, to) in [(37, 49), (0, 46), (21, 25)] {
        assert_eq!(after(from, to, Outcome::Arrived), Hold);
        assert_eq!(after(from, to, Outcome::NotSent), Stay);
        assert_eq!(after(from, to, Outcome::NotArrived), Back);
        assert_eq!(after(from, to, Outcome::Rails), Back);
    }
    for (from, to) in [(49, 37), (46, 0), (25, 21)] {
        assert_eq!(after(from, to, Outcome::Arrived), Hold);
        assert_eq!(after(from, to, Outcome::NotSent), Stay);
        // Clocks first: a clock that did not arrive left the voltage where it was.
        assert_eq!(after(from, to, Outcome::NotArrived), Back);
        assert_eq!(after(from, to, Outcome::Rails), Release);
    }
    // The way back held only when it arrived (the plan's own rule).
    assert!(hold(Outcome::Arrived));
    for back in [Outcome::NotArrived, Outcome::Rails, Outcome::NotSent] {
        assert!(!hold(back));
    }
    // Walking down after a failed way back starts where the card is.
    assert_eq!(rung_after_failed_back(37, 49, Outcome::NotSent), 49);
    assert_eq!(rung_after_failed_back(37, 49, Outcome::NotArrived), 37);
    assert_eq!(rung_after_failed_back(37, 49, Outcome::Rails), 37);
}

/// The way back from a failed move up passes the plan's checks on both cards.
#[test]
fn the_way_back_from_every_limit_move_up_passes_the_checks() {
    for (bus, boot_uv) in [(0x0a, BOOT_0A), (0x09, BOOT_09)] {
        let plan = card_plan(bus);
        let cap = caps(&plan, boot_uv);
        let ceiling = plan.aim();
        let at = |rung: usize| plan.point(rung).unwrap();
        for from in 0..ceiling {
            for to in from + 1..=ceiling {
                let (up, _) = plan
                    .check_limit_jump(from, to, ceiling, &at(from), cap)
                    .unwrap();
                let (back, order) = plan.check_limit_jump(to, from, ceiling, &up, cap).unwrap();
                assert_eq!(back, at(from));
                assert_eq!(order, Order::ClockFirst);
            }
        }
    }
}

/// A failed or refused rung stays blocked only while the limit is the same.
#[test]
fn a_blocked_rung_is_tried_again_once_the_limit_changes() {
    let blocked = Blocked {
        rung: 49,
        limit: None,
        at_ms: 0,
    };
    assert!(blocked.blocks(49, None));
    assert!(!blocked.blocks(37, None));
    assert!(!blocked.blocks(49, Some(2_227_000)));
    assert!(!blocked.holds(Some(2_379_000)));
    let limited = Blocked {
        rung: 37,
        limit: Some(2_227_000),
        at_ms: 0,
    };
    assert!(limited.blocks(37, Some(2_227_000)));
    assert!(!limited.blocks(37, None));
}

/// The rung the next tick moves to under the lowered ceiling (no limit: the plan's own rung).
fn next_rung(plan: &Plan, failures: &UpFailures, limit: Option<u32>) -> usize {
    limit_rung(plan.rungs, failures.ceiling(plan.aim()), limit)
}

/// Stage 2 fails from rung 0 (a wake from idle, `-rac` after idle): the plan's stage 1 next,
/// then the rung below each failed one; the third failure stops the moves up.
#[test]
fn stage_2_failing_from_rung_0_falls_back_to_stage_1() {
    for (bus, top, high) in [(0x0a, 46, 49), (0x09, 43, 46)] {
        let plan = card_plan(bus);
        assert_eq!((plan.top, plan.high, plan.aim()), (top, Some(high), high));
        let mut failures = UpFailures::NONE;
        failures.follow(None);
        assert_eq!(next_rung(&plan, &failures, None), high);
        let after = failures.failed_up(&plan, 0, high, 0);
        assert_eq!(after, AfterUpFailure::Lowered(top));
        assert_eq!(next_rung(&plan, &failures, None), top);
        // An application limit below the ceiling still holds its own rung.
        assert_eq!(next_rung(&plan, &failures, Some(1_797_000)), {
            limit_rung(plan.rungs, high, Some(1_797_000))
        });
        let after = failures.failed_up(&plan, 0, top, 0);
        assert_eq!(after, AfterUpFailure::Lowered(top - 1));
        assert_eq!(next_rung(&plan, &failures, None), top - 1);
        assert!(!failures.stopped());
        let after = failures.failed_up(&plan, 0, top - 1, 0);
        assert_eq!(after, AfterUpFailure::Stopped);
        assert!(failures.stopped());
        // Idle and wake do not lift it; only another application limit does.
        failures.follow(None);
        assert!(failures.stopped());
        failures.follow(Some(2_227_000));
        assert_eq!(failures, {
            let mut fresh = UpFailures::NONE;
            fresh.follow(Some(2_227_000));
            fresh
        });
        assert_eq!(failures.ceiling(high), high);
    }
}

/// Stage 2 fails from a mid rung: stage 1 when it is above the rung held, otherwise the rung
/// below stage 2.
#[test]
fn stage_2_failing_from_a_mid_rung() {
    for bus in [0x0a, 0x09] {
        let plan = card_plan(bus);
        let (top, high) = (plan.top, plan.high.unwrap());
        // From a quiet-mode rung (`-rac` after `-ac 715,1063`).
        let held = limit_rung(plan.rungs, high, Some(2_126_000));
        assert!(held < top);
        let mut failures = UpFailures::NONE;
        let after = failures.failed_up(&plan, held, high, 0);
        assert_eq!(after, AfterUpFailure::Lowered(top));
        // From a rung between stage 1 and stage 2: the rung below stage 2.
        let mut failures = UpFailures::NONE;
        let after = failures.failed_up(&plan, top + 1, high, 0);
        assert_eq!(after, AfterUpFailure::Lowered(high - 1));
        // From stage 1 itself: the rung below stage 2 too.
        let mut failures = UpFailures::NONE;
        let after = failures.failed_up(&plan, top, high, 0);
        assert_eq!(after, AfterUpFailure::Lowered(high - 1));
        assert_eq!(lowered_ceiling(&plan, top, high), high - 1);
    }
}

/// A mid rung fails: the rung below it; a ceiling never rises again within the limit.
#[test]
fn a_mid_rung_failing_lowers_the_ceiling_below_it() {
    for bus in [0x0a, 0x09] {
        let plan = card_plan(bus);
        let high = plan.aim();
        let (held, failed) = (
            limit_rung(plan.rungs, high, Some(1_797_000)),
            limit_rung(plan.rungs, high, Some(1_898_000)),
        );
        assert!(failed > held + 1);
        let mut failures = UpFailures::NONE;
        failures.follow(Some(1_898_000));
        assert_eq!(
            failures.failed_up(&plan, held, failed, 0),
            AfterUpFailure::Lowered(failed - 1)
        );
        assert_eq!(next_rung(&plan, &failures, Some(1_898_000)), failed - 1);
        // A later failure higher up keeps the lower ceiling.
        failures.failed_up(&plan, held, high, 0);
        assert_eq!(failures.ceiling(high), failed - 1);
    }
}

/// Three failures in a row stop the moves up; a move up that arrives in between restarts the
/// count (the ceiling stays).
#[test]
fn three_failures_in_a_row_stop_the_moves_up() {
    let plan = card_plan(0x0a);
    let mut failures = UpFailures::NONE;
    failures.failed_up(&plan, 0, 49, 0);
    failures.failed_up(&plan, 0, 46, 0);
    failures.arrived_up();
    assert!(!failures.stopped());
    use AfterUpFailure::Lowered;
    assert_eq!(failures.failed_up(&plan, 0, 45, 0), Lowered(44));
    assert_eq!(failures.failed_up(&plan, 0, 44, 0), Lowered(43));
    assert_eq!(failures.failed_up(&plan, 0, 43, 0), AfterUpFailure::Stopped);
    assert!(failures.stopped());
    assert_eq!(failures.ceiling(49), 42);
}

/// The floor: a limit below the 797 MHz points holds them; idle still reaches rung 0.
#[test]
fn limits_never_aim_below_the_floor_rung() {
    for (bus, floor_khz) in [(0x0a, 1_569_000), (0x09, 1_518_000)] {
        let plan = card_plan(bus);
        let floor = floor_rung(plan.rungs);
        assert_eq!(plan.rungs[floor].clocks[0], floor_khz);
        let high = plan.aim();
        // 797 MHz holds the floor; anything lower too (today's 1113000 mistake included).
        for limit in [1_594_000, 1_113_000, 810_000, 50_000] {
            assert_eq!(target_rung(plan.rungs, high, Some(limit), false), floor);
        }
        // Above it, the limit's own rung; no limit, the plan's.
        let quiet = target_rung(plan.rungs, high, Some(1_797_000), false);
        assert_eq!(plan.rungs[quiet].clocks[0], 1_797_000);
        assert_eq!(target_rung(plan.rungs, high, None, false), high);
        // The idle drop goes to rung 0.
        assert_eq!(target_rung(plan.rungs, high, Some(810_000), true), 0);
        // A ceiling below the floor stays the ceiling.
        assert_eq!(target_rung(plan.rungs, floor - 1, None, false), floor - 1);
        // A failure that would put the ceiling below the floor stops the moves up.
        let mut failures = UpFailures::NONE;
        let after = failures.failed_up(&plan, 0, floor, 0);
        assert_eq!(after, AfterUpFailure::Stopped);
        assert_eq!(failures.failures(), 1);
        // One just above the floor does not.
        let mut failures = UpFailures::NONE;
        let after = failures.failed_up(&plan, floor, floor + 1, 0);
        assert_eq!(after, AfterUpFailure::Lowered(floor));
    }
}

/// The way back from every limit move down whose clock did not arrive (the regulators still at
/// the rung held) passes the plan's checks on both cards, voltage first, to the rung held.
#[test]
fn the_way_back_from_every_limit_move_down_passes_the_checks() {
    for (bus, boot_uv) in [(0x0a, BOOT_0A), (0x09, BOOT_09)] {
        let plan = card_plan(bus);
        let cap = caps(&plan, boot_uv);
        let ceiling = plan.aim();
        let at = |rung: usize| plan.point(rung).unwrap();
        for from in 1..=ceiling {
            for to in 0..from {
                let (down, order) = plan
                    .check_limit_jump(from, to, ceiling, &at(from), cap)
                    .unwrap();
                assert_eq!(order, Order::ClockFirst);
                let (back, order) = plan
                    .check_limit_jump(to, from, ceiling, &down, cap)
                    .unwrap();
                assert_eq!(back, at(from));
                assert_eq!(order, Order::VoltageFirst);
            }
        }
    }
}

/// The default flag (input word 0x24 = 1): word 0 0xff, the flag kept, the default clock.
#[test]
fn the_default_control_carries_the_default_clock() {
    let mut control = vec![0u8; CONTROL_BYTES];
    control[DEFAULT_FLAG_OFFSET] = 1;
    assert!(vpstates_control(&mut control, 2227));
    let word = |offset: usize| u32::from_le_bytes(control[offset..offset + 4].try_into().unwrap());
    assert_eq!(
        (word(0), word(4), word(DEFAULT_FLAG_OFFSET)),
        (DEFAULT_VERSION, MASK, 1)
    );
    let gpc = u16::from_le_bytes([control[APP_CLOCK_OFFSET], control[APP_CLOCK_OFFSET + 1]]);
    assert_eq!(gpc, DEFAULT_MHZ2);
    // Any other value there is the plain control.
    let mut plain = vec![0u8; CONTROL_BYTES];
    plain[DEFAULT_FLAG_OFFSET] = 2;
    assert!(vpstates_control(&mut plain, 2227));
    assert_eq!(plain[0..4], VERSION.to_le_bytes());
    assert_eq!(plain[DEFAULT_FLAG_OFFSET], 0);
}

/// Report 52: card 0a's move up from 0x2d to 0x2e failed once, hot; the lowered ceiling lifts
/// after the cool-down, the count stays, and the third failure in a row still stops.
#[test]
fn a_lowered_ceiling_lifts_after_the_cooldown_and_the_count_stays() {
    let plan = card_plan(0x0a);
    let mut failures = UpFailures::NONE;
    let t0 = 1_000_000u64;
    assert_eq!(
        failures.failed_up(&plan, 0x2d, 0x2e, t0),
        AfterUpFailure::Lowered(0x2d)
    );
    assert_eq!(failures.ceiling(49), 0x2d);
    assert_eq!(failures.expire(t0 + COOLDOWN_MS - 1), None);
    assert_eq!(failures.ceiling(49), 0x2d);
    assert_eq!(failures.expire(t0 + COOLDOWN_MS), Some(0x2d));
    assert_eq!(failures.ceiling(49), 49);
    assert_eq!(failures.expire(t0 + 2 * COOLDOWN_MS), None);
    assert_eq!(failures.failures(), 1);
    // Fails again: lowered again, counted on.
    let t1 = t0 + COOLDOWN_MS + 5_000;
    assert_eq!(
        failures.failed_up(&plan, 0x2d, 0x2e, t1),
        AfterUpFailure::Lowered(0x2d)
    );
    assert_eq!(failures.failures(), 2);
    // The cool-down counts from the last lowering.
    assert_eq!(failures.expire(t0 + 2 * COOLDOWN_MS), None);
    assert_eq!(failures.expire(t1 + COOLDOWN_MS), Some(0x2d));
    // A third failure in a row is the hard stop: it never expires.
    let t2 = t1 + COOLDOWN_MS + 5_000;
    assert_eq!(
        failures.failed_up(&plan, 0x2d, 0x2e, t2),
        AfterUpFailure::Stopped
    );
    assert!(failures.stopped());
    assert_eq!(failures.expire(t2 + 10 * COOLDOWN_MS), None);
    assert!(failures.stopped());
    // A move up that arrived in between starts the count again (as before).
    let mut failures = UpFailures::NONE;
    failures.failed_up(&plan, 0x2d, 0x2e, t0);
    failures.arrived_up();
    failures.failed_up(&plan, 0x2d, 0x2e, t1);
    failures.failed_up(&plan, 0x2d, 0x2e, t2);
    assert!(!failures.stopped());
    // A changed limit still lifts everything at once.
    failures.follow(Some(2_227_000));
    assert_eq!(failures, {
        let mut none = UpFailures::NONE;
        none.follow(Some(2_227_000));
        none
    });
}

#[test]
fn a_blocked_rung_is_tried_again_after_the_cooldown() {
    let blocked = Blocked {
        rung: 0x2e,
        limit: None,
        at_ms: 7_000,
    };
    assert!(!blocked.expired(7_000 + COOLDOWN_MS - 1));
    assert!(blocked.expired(7_000 + COOLDOWN_MS));
    assert_eq!(COOLDOWN_MS, 600_000);
}
