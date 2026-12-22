extern crate std;
use super::*;
use std::vec::Vec;

const FLOOR: usize = 10;
const TOP: usize = 30;
const CAP: u32 = 150_000;

fn input(reading: u32, held: usize) -> Input {
    Input {
        cap_mw: Some(CAP),
        reading_mw: Some(reading),
        held,
        free: TOP,
        floor: FLOOR,
        settled: true,
    }
}

/// Ticks `seconds` with `input`, returning every decision that was not `None`.
fn run(governor: &mut Governor, seconds: u32, input: Input) -> Vec<Decision> {
    (0..seconds)
        .map(|_| governor.tick(input))
        .filter(|decision| *decision != Decision::None)
        .collect()
}

#[test]
fn the_cap_is_active_only_below_the_default() {
    assert_eq!(active_cap(150_000, 250_000), Some(150_000));
    assert_eq!(active_cap(250_000, 250_000), None);
    assert_eq!(active_cap(260_000, 250_000), None);
    assert_eq!(active_cap(0, 250_000), None);
}

#[test]
fn over_the_cap_steps_down_one_rung_per_full_window() {
    let mut governor = Governor::NEW;
    // Four readings: no decision before the window is full.
    assert!(run(&mut governor, 4, input(160_000, TOP)).is_empty());
    assert_eq!(
        governor.tick(input(160_000, TOP)),
        Decision::Down {
            from: TOP,
            to: TOP - 1,
            mean_mw: 160_000
        }
    );
    assert_eq!(governor.ceiling(), Some(TOP - 1));
    assert_eq!(governor.apply(TOP), TOP - 1);
    // Until the card is at the new rung nothing more happens (the window restarts there).
    assert!(run(&mut governor, 3, input(160_000, TOP)).is_empty());
    assert!(run(&mut governor, 4, input(158_000, TOP - 1)).is_empty());
    assert_eq!(
        governor.tick(input(158_000, TOP - 1)),
        Decision::Down {
            from: TOP - 1,
            to: TOP - 2,
            mean_mw: 158_000
        }
    );
}

#[test]
fn a_mean_not_a_single_reading_decides() {
    let mut governor = Governor::NEW;
    for reading in [140_000, 140_000, 140_000, 140_000, 170_000] {
        assert_eq!(governor.tick(input(reading, TOP)), Decision::None);
    }
    // Mean 146 W: under the cap, and no ceiling to raise.
    assert_eq!(governor.ceiling(), None);
}

#[test]
fn below_the_cap_by_the_margin_steps_up_after_the_hold() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    run(&mut governor, 5, input(152_000, TOP - 1));
    assert_eq!(governor.ceiling(), Some(TOP - 2));
    // Load drops: 135 W at TOP - 2. The window refills (5 s), then the hold. TOP - 1 is the
    // rung the last step down left for being over, so the long hold applies, not the short.
    let quiet = input(135_000, TOP - 2);
    let decisions = run(&mut governor, 4 + UP_HOLD_S - 1, quiet);
    assert!(decisions.is_empty(), "{decisions:?}");
    let decisions = run(&mut governor, UP_HOLD_BACK_S - UP_HOLD_S + 1, quiet);
    assert_eq!(
        decisions,
        [Decision::Up {
            from: TOP - 2,
            to: TOP - 1,
            mean_mw: 135_000
        }]
    );
}

#[test]
fn inside_the_margin_nothing_moves_so_two_rungs_do_not_hunt() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(155_000, TOP));
    assert_eq!(governor.ceiling(), Some(TOP - 1));
    // 145 W at TOP - 1: below the cap but inside the margin: held for good.
    assert!(run(&mut governor, 600, input(145_000, TOP - 1)).is_empty());
    assert_eq!(governor.ceiling(), Some(TOP - 1));
}

#[test]
fn stepping_up_to_the_free_rung_releases() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    // The application clock limit was lowered meanwhile: free is TOP - 1 = the ceiling.
    let low = Input {
        free: TOP - 1,
        ..input(100_000, TOP - 1)
    };
    let decisions = run(&mut governor, 4 + UP_HOLD_BACK_S, low);
    assert_eq!(decisions, [Decision::Released { mean_mw: 100_000 }]);
    assert_eq!(governor.ceiling(), None);
    assert_eq!(governor.apply(TOP), TOP);
}

#[test]
fn the_floor_holds_and_warns_once() {
    let mut governor = Governor::NEW;
    let at_floor = Input {
        free: FLOOR,
        ..input(200_000, FLOOR)
    };
    let decisions = run(&mut governor, 60, at_floor);
    assert_eq!(
        decisions,
        [Decision::Floor {
            rung: FLOOR,
            mean_mw: 200_000
        }]
    );
    assert_eq!(governor.ceiling(), None);
    // Stepping down onto the floor, then over again: one warning there too.
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(200_000, FLOOR + 1));
    assert_eq!(governor.ceiling(), Some(FLOOR));
    let decisions = run(&mut governor, 60, input(200_000, FLOOR));
    assert_eq!(
        decisions,
        [Decision::Floor {
            rung: FLOOR,
            mean_mw: 200_000
        }]
    );
    assert_eq!(governor.ceiling(), Some(FLOOR));
}

#[test]
fn every_stay_at_the_floor_warns_once() {
    let mut governor = Governor::NEW;
    let warning = [Decision::Floor {
        rung: FLOOR,
        mean_mw: 200_000,
    }];
    // The application clock limit at the floor rung.
    let at_floor = Input {
        free: FLOOR,
        ..input(200_000, FLOOR)
    };
    assert_eq!(run(&mut governor, 60, at_floor), warning);
    // Idle and a move under way in between: the same stay.
    assert!(run(&mut governor, 60, input(40_000, 0)).is_empty());
    let moving = Input {
        settled: false,
        ..at_floor
    };
    assert!(run(&mut governor, 3, moving).is_empty());
    assert!(run(&mut governor, 60, at_floor).is_empty());
    // The limit raised, the card up a rung under the cap, then back: a new stay.
    let above = Input {
        free: FLOOR + 1,
        ..input(145_000, FLOOR + 1)
    };
    assert!(run(&mut governor, 10, above).is_empty());
    assert_eq!(run(&mut governor, 60, at_floor), warning);
}

/// A move down that never lands: the ceiling goes on down from itself, not from the rung held.
#[test]
fn a_refused_move_down_does_not_stop_the_governor() {
    let mut governor = Governor::NEW;
    let stuck = input(160_000, TOP);
    let steps: Vec<_> = run(&mut governor, 15, stuck);
    let down = |from: usize| Decision::Down {
        from,
        to: from - 1,
        mean_mw: 160_000,
    };
    assert_eq!(steps, [down(TOP), down(TOP - 1), down(TOP - 2)]);
    // Down to the floor, never past it, and one warning there.
    let rest = run(&mut governor, 600, stuck);
    assert_eq!(rest.len(), TOP - 3 - FLOOR + 1);
    assert!(matches!(
        rest.last(),
        Some(Decision::Floor { rung: FLOOR, .. })
    ));
    assert_eq!(governor.ceiling(), Some(FLOOR));
}

#[test]
fn a_lost_reading_holds_never_raises_and_warns_once() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    let lost = Input {
        reading_mw: None,
        ..input(0, TOP - 1)
    };
    let decisions = run(&mut governor, 300, lost);
    assert_eq!(
        decisions,
        [Decision::Lost {
            ceiling: Some(TOP - 1)
        }]
    );
    assert_eq!(governor.ceiling(), Some(TOP - 1));
    // Back: the window starts again, and a second loss warns again.
    assert!(run(&mut governor, 4, input(140_000, TOP - 1)).is_empty());
    let decisions = run(&mut governor, LOST_S, lost);
    assert_eq!(decisions.len(), 1);
}

#[test]
fn clearing_the_cap_releases_at_once() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    let cleared = Input {
        cap_mw: None,
        ..input(160_000, TOP - 1)
    };
    assert_eq!(governor.tick(cleared), Decision::Released { mean_mw: 0 });
    assert_eq!(governor.ceiling(), None);
    assert_eq!(governor.tick(cleared), Decision::None);
    // Without a cap a reading over anything moves nothing.
    assert!(run(&mut governor, 30, cleared).is_empty());
}

#[test]
fn the_application_clock_limit_below_the_ceiling_wins() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    assert_eq!(governor.ceiling(), Some(TOP - 1));
    // -ac lowers the limit to TOP - 5: the effective ceiling is the lower of the two.
    assert_eq!(governor.apply(TOP - 5), TOP - 5);
    // Over the cap there: the next step goes one below the rung held.
    let low = Input {
        free: TOP - 5,
        ..input(155_000, TOP - 5)
    };
    let decisions = run(&mut governor, 5, low);
    assert_eq!(
        decisions,
        [Decision::Down {
            from: TOP - 5,
            to: TOP - 6,
            mean_mw: 155_000
        }]
    );
}

#[test]
fn a_failed_moves_lowered_ceiling_counts_as_free() {
    // A failed move up lowered the plan's ceiling to TOP - 3 (`UpFailures`): `free` is then
    // TOP - 3 and the governor works below it; a step up never passes it.
    let mut governor = Governor::NEW;
    let lowered = |reading, held| Input {
        free: TOP - 3,
        ..input(reading, held)
    };
    run(&mut governor, 5, lowered(160_000, TOP - 3));
    assert_eq!(governor.ceiling(), Some(TOP - 4));
    let decisions = run(&mut governor, 4 + UP_HOLD_BACK_S, lowered(120_000, TOP - 4));
    assert_eq!(decisions, [Decision::Released { mean_mw: 120_000 }]);
}

#[test]
fn idle_and_moves_under_way_are_not_counted() {
    let mut governor = Governor::NEW;
    run(&mut governor, 5, input(160_000, TOP));
    // Idle drop to rung 0 (below the floor): low readings never raise the ceiling.
    assert!(run(&mut governor, 600, input(40_000, 0)).is_empty());
    assert_eq!(governor.ceiling(), Some(TOP - 1));
    // A move in its watch: nothing counted either.
    let moving = Input {
        settled: false,
        ..input(300_000, TOP - 1)
    };
    assert!(run(&mut governor, 30, moving).is_empty());
    // A wake returns to the ceiling (the limit moves use `apply`), then the window refills.
    assert_eq!(governor.apply(TOP), TOP - 1);
    assert!(run(&mut governor, 4, input(160_000, TOP - 1)).is_empty());
    assert!(matches!(
        governor.tick(input(160_000, TOP - 1)),
        Decision::Down { .. }
    ));
}

#[test]
fn a_new_cap_starts_the_window_again() {
    let mut governor = Governor::NEW;
    run(&mut governor, 4, input(160_000, TOP));
    let higher = Input {
        cap_mw: Some(175_000),
        ..input(160_000, TOP)
    };
    assert!(run(&mut governor, 30, higher).is_empty());
    assert_eq!(governor.ceiling(), None);
}

/// A card that follows the governor's ceiling, one move taking `MOVE_S` seconds (not settled
/// meanwhile), with a power per rung. Returns the seconds at which the governor stepped up.
fn follow(power: &dyn Fn(usize) -> u32, start: usize, seconds: u32) -> (usize, Vec<u32>) {
    const MOVE_S: u32 = 3;
    let mut governor = Governor::NEW;
    let (mut held, mut moving, mut ups) = (start, 0u32, Vec::new());
    for second in 0..seconds {
        let settled = moving == 0;
        moving = moving.saturating_sub(1);
        let decision = governor.tick(Input {
            settled,
            ..input(power(held), held)
        });
        if matches!(decision, Decision::Up { .. } | Decision::Released { .. }) {
            ups.push(second);
        }
        let want = governor.apply(TOP);
        if settled && want != held {
            held = want;
            moving = MOVE_S;
        }
    }
    (held, ups)
}

/// Report 52 under a 150 W cap: a rung held low (`gp100_held_low`) draws what the rung below
/// draws (card 0a: 0x2d 1252 MHz and 0x2e held at 1252 MHz, both about 141.8 W). Inside the
/// margin the governor stays at the held-low rung for good: no flapping between the two.
#[test]
fn a_held_low_rung_inside_the_margin_stays() {
    let (low, held_low) = (TOP - 5, TOP - 4);
    let power = |rung: usize| match rung {
        r if r <= low => 141_800,
        r if r == held_low => 141_800,
        r if r == held_low + 1 => 152_000,
        _ => 160_000,
    };
    let (held, ups) = follow(&power, TOP, 1800);
    assert_eq!(held, held_low);
    assert!(ups.is_empty(), "{ups:?}");
}

/// The same rung below the margin: the governor tries the rung above (higher rails, a normal
/// move) and comes back when it is over, at most once per `UP_HOLD_BACK_S`: bounded, as for
/// any two rungs that straddle the cap.
#[test]
fn a_held_low_rung_below_the_margin_retries_the_rung_above_slowly() {
    let held_low = TOP - 4;
    let power = |rung: usize| match rung {
        r if r <= held_low => 138_000,
        r if r == held_low + 1 => 152_000,
        _ => 160_000,
    };
    let (held, ups) = follow(&power, TOP, 1800);
    assert!(held == held_low || held == held_low + 1);
    assert!(ups.len() >= 2);
    for pair in ups.windows(2) {
        assert!(pair[1] - pair[0] >= UP_HOLD_BACK_S, "{ups:?}");
    }
}
