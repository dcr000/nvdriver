use super::*;

/// GR (engine 0) and two copy engines in nouveau's word layout; DATA and ENGINE_TYPE words and
/// an ENUM word without the engine bit add nothing.
#[test]
fn the_engines_come_from_the_device_info_enum_words() {
    let enum_word = |engine: u32| 2 | 0x20 | engine << 26 | 1 << 31;
    let words = [
        0x0000_0001 | 1 << 31,
        enum_word(0),
        0,
        0x0000_0003,
        enum_word(1),
        enum_word(2),
        2 | 0x10 | 7 << 26,
        1 | 0x3c00_0000,
    ];
    assert_eq!(engine_mask(words), 0b111);
    assert_eq!(engine_mask([0u32; 64]), 0);
    assert_eq!(engine_mask([2 | 0x20 | 15 << 26]), 1 << 15);
}

#[test]
fn work_unknown_and_context_switches_are_never_idle() {
    let mask = 0b101;
    let quiet = |_id| Some(0x0000_2005);
    // A resident context (CTX_STATUS valid), no engine busy: idle.
    assert_eq!(look(Some(0), mask, quiet), Seen::Idle);
    // GR busy, or GR unknown.
    assert_eq!(look(Some(1), mask, quiet), Seen::Graphics(1));
    assert_eq!(look(None, mask, quiet), Seen::Graphics(u32::MAX));
    assert_eq!(
        look(Some(0xbadf_1100), mask, quiet),
        Seen::Graphics(0xbadf_1100)
    );
    // An engine busy, switching, unreadable or reading a PRI error.
    let one = |word: Option<u32>| move |id| if id == 2 { word } else { Some(0) };
    let busy = 1 << 31 | 0x2005;
    assert_eq!(look(Some(0), mask, one(Some(busy))), Seen::Engine(2, busy));
    let switching = 0x0000_e005;
    let seen = look(Some(0), mask, one(Some(switching)));
    assert_eq!(seen, Seen::Engine(2, switching));
    assert_eq!(look(Some(0), mask, one(None)), Seen::Engine(2, u32::MAX));
    let error = 0xbadf_5040;
    let seen = look(Some(0), mask, one(Some(error)));
    assert_eq!(seen, Seen::Engine(2, error));
    // Engines outside the mask are not read.
    assert_eq!(look(Some(0), 0b1, one(Some(busy))), Seen::Idle);
    // No engine found: never idle.
    assert!(!look(Some(0), 0, quiet).idle());
    assert_eq!(Seen::Graphics(1).code(), (1 << 31, 1));
    assert_eq!(Seen::Engine(2, busy).code(), (2, busy));
}

/// Idle only after the whole idle time without work; awake at the first work.
#[test]
fn idle_after_the_whole_time_awake_at_once() {
    let mut watch = IdleWatch::NEW;
    let after = 30_000;
    assert_eq!(watch.sample(1_000, true, after), Change::None);
    assert_eq!(watch.sample(30_900, true, after), Change::None);
    // Work at 31 s restarts the count.
    assert_eq!(watch.sample(31_000, false, after), Change::None);
    assert_eq!(watch.sample(31_100, true, after), Change::None);
    assert_eq!(watch.sample(61_000, true, after), Change::None);
    assert!(!watch.idle());
    assert_eq!(watch.sample(61_100, true, after), Change::WentIdle(30_000));
    assert!(watch.idle());
    assert_eq!(watch.sample(90_000, true, after), Change::None);
    assert_eq!(watch.sample(100_100, false, after), Change::Woke(39_000));
    assert!(!watch.idle());
    assert_eq!(watch.sample(100_200, false, after), Change::None);
}

/// A long kernel keeps the engine busy at every look: never idle, however long.
#[test]
fn a_long_kernel_never_goes_idle() {
    let mut watch = IdleWatch::NEW;
    for tick in 0..100_000u64 {
        assert_eq!(watch.sample(tick * 100, false, 5_000), Change::None);
    }
    assert!(!watch.idle());
}

#[test]
fn off_never_goes_idle() {
    let mut watch = IdleWatch::NEW;
    for tick in 0..1_000u64 {
        assert_eq!(watch.sample(tick * 100, true, 0), Change::None);
    }
    assert_eq!((after_ms(0), after_ms(60), after_ms(3601)), (0, 60_000, 0));
}

/// The target: the lower of the application clock limit and rung 0's clock while idle.
#[test]
fn the_idle_target_and_the_limit_combine_as_the_lower() {
    let idle_khz = 810_000;
    assert_eq!(target_limit(None, false, idle_khz), None);
    let limit = Some(2_227_000);
    assert_eq!(target_limit(limit, false, idle_khz), limit);
    assert_eq!(target_limit(None, true, idle_khz), Some(idle_khz));
    assert_eq!(target_limit(limit, true, idle_khz), Some(idle_khz));
    assert_eq!(target_limit(Some(50_000), true, idle_khz), Some(50_000));
}

/// While idle the target is rung 0 on both cards, with or without a limit.
#[test]
fn idle_holds_rung_0_on_both_cards() {
    use crate::gpu::gp100_app_clock::limit_rung;
    use crate::gpu::gp100_ladder::{plan, PlanTop};
    for bus in [0x0a, 0x09] {
        let plan = plan(0, bus, 0, 0, PlanTop::Stock).unwrap();
        let idle_khz = plan.rungs[0].clocks[0];
        assert_eq!(idle_khz, 810_000);
        for limit in [None, Some(2_227_000), Some(1_594_000)] {
            let target = target_limit(limit, true, idle_khz);
            assert_eq!(limit_rung(plan.rungs, plan.aim(), target), 0);
            let awake = target_limit(limit, false, idle_khz);
            assert_eq!(awake, limit);
        }
    }
}

/// A CUDA context creation allocates a channel group and GPFIFO channels (classes 0xa06c and
/// 0xc06f in the recorded program start); nvidia-smi's classes (0x41, 0x80, 0x2080, 0xc640)
/// and the context's other objects are not starts.
#[test]
fn only_channel_group_and_gpfifo_allocations_are_client_starts() {
    for class in [0xa06c, 0xc06f, 0xb06f, 0xa06f] {
        assert!(client_start_class(class), "{class:#x}");
    }
    for class in [
        0x41, 0x80, 0x2080, 0x2081, 0xc640, 0x90f1, 0xc0c0, 0xc0b5, 0x3e, 0x40, 0x83de,
    ] {
        assert!(!client_start_class(class), "{class:#x}");
    }
}

/// The first look takes the count; a changed count (also across the wrap) is a start once.
#[test]
fn a_changed_start_count_is_one_start() {
    let mut watch = StartWatch::NEW;
    assert!(!watch.sample(5));
    assert!(!watch.sample(5));
    assert!(watch.sample(7));
    assert!(!watch.sample(7));
    let mut watch = StartWatch::NEW;
    assert!(!watch.sample(u32::MAX));
    assert!(watch.sample(0));
}

/// A start while idle wakes the card like an engine seen busy, and restarts the idle time.
#[test]
fn a_start_wakes_and_restarts_the_idle_time() {
    let mut watch = IdleWatch::NEW;
    let mut starts = StartWatch::NEW;
    let mut look = |now: u64, engines_idle: bool, count: u32| {
        let started = starts.sample(count);
        watch.sample(now, engines_idle && !started, 30_000)
    };
    assert_eq!(look(0, true, 0), Change::None);
    assert_eq!(look(30_000, true, 0), Change::WentIdle(30_000));
    assert_eq!(look(40_000, true, 1), Change::Woke(10_000));
    assert_eq!(look(40_100, true, 1), Change::None);
    assert_eq!(look(69_000, true, 1), Change::None);
    // A start 29 s into the idle time: it begins again from the next quiet look.
    assert_eq!(look(70_000, true, 2), Change::None);
    assert_eq!(look(70_100, true, 2), Change::None);
    assert_eq!(look(100_000, true, 2), Change::None);
    assert_eq!(look(100_100, true, 2), Change::WentIdle(30_000));
}
