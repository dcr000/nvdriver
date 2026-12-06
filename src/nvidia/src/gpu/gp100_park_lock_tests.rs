use super::*;

const MS: u64 = 1_000_000;
const S: u64 = 1_000 * MS;

#[test]
fn blocks_only_with_the_parameter_a_hold_and_no_clock_control() {
    assert_eq!(mode(BLOCK, false, true), Mode::Block);
    assert_eq!(mode(0, false, true), Mode::Try);
    assert_eq!(mode(2, false, true), Mode::Try);
    // GP107: the loop serves clock requests that an ioctl waits for under the mutex.
    assert_eq!(mode(BLOCK, true, true), Mode::Try);
    assert_eq!(mode(BLOCK, true, false), Mode::Try);
    // No hold: nothing to lock for.
    assert_eq!(mode(BLOCK, false, false), Mode::Try);
}

#[test]
fn a_short_wake_blocks_only_for_a_watch() {
    assert!(short_wake_blocks(Mode::Block, true));
    assert!(!short_wake_blocks(Mode::Block, false));
    assert!(!short_wake_blocks(Mode::Try, true));
    assert!(!short_wake_blocks(Mode::Try, false));
}

#[test]
fn a_quiet_window_is_not_noted() {
    let mut s = Stats::new(5 * S);
    for i in 1..=60u64 {
        s.locked(20_000);
        s.tick(5 * S + i * S);
        s.unlocked(300_000);
    }
    assert_eq!(s.window_end(5 * S + 59 * S), None, "before the window ends");
    assert_eq!(s.window_end(5 * S + 60 * S), None, "quiet");
    assert_eq!(s.totals(65 * S), [60, 0, 300, 1000]);
}

#[test]
fn a_starved_try_window_shows_its_longest_gap() {
    // Report 54's pattern: ticks at 3, 8, 15.9 and 34.2 s.
    let mut s = Stats::new(0);
    for t in [3 * S, 8 * S, 15_943 * MS, 34_164 * MS] {
        s.locked(0);
        s.tick(t);
        s.unlocked(2 * MS);
    }
    assert_eq!(
        s.window_end(60 * S),
        Some([4, 0, 2000, 25_836]),
        "the open gap 34.2 s to 60 s"
    );
    assert_eq!(s.totals(60 * S), [4, 0, 2000, 25_836]);
}

#[test]
fn a_long_wait_is_contention_and_the_next_window_starts_empty() {
    let mut s = Stats::new(0);
    s.locked(40 * MS);
    s.tick(S);
    s.unlocked(1_500_000);
    s.locked(3 * MS);
    s.tick(2 * S);
    s.unlocked(800_000);
    assert_eq!(s.window_end(60 * S + 500 * MS), Some([2, 40, 1500, 58_500]));
    // The next window: ticks every second, short waits.
    for i in 1..=60u64 {
        s.locked(MS);
        s.tick(60 * S + i * S);
        s.unlocked(100_000);
    }
    assert_eq!(s.window_end(121 * S), None);
    // The gap from 2 s to 61 s counts whole in the totals, from 60.5 s in the second window.
    assert_eq!(s.totals(121 * S), [62, 40, 1500, 59_000]);
}

#[test]
fn values_saturate() {
    let mut s = Stats::new(0);
    s.locked(u64::MAX);
    s.unlocked(u64::MAX);
    s.tick(u64::MAX);
    assert_eq!(
        s.window_end(u64::MAX),
        Some([1, u32::MAX, u32::MAX, u32::MAX])
    );
    assert_eq!(s.totals(u64::MAX), [1, u32::MAX, u32::MAX, u32::MAX]);
}

#[test]
fn the_totals_count_a_gap_still_open() {
    let mut s = Stats::new(0);
    s.locked(0);
    s.tick(S);
    s.unlocked(MS);
    assert_eq!(s.totals(20 * S), [1, 0, 1000, 19_000]);
}
