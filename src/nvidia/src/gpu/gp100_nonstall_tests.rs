extern crate std;

use super::*;
use std::collections::HashMap;
use std::vec::Vec;

const CHAIN: u32 = 0x8000_0000;

fn engine_type(kind: u32) -> u32 {
    kind << 2 | 3 | CHAIN
}
fn data(inst: u32) -> u32 {
    inst << 26 | 1 | CHAIN
}
fn enum_intr(intr: u32) -> u32 {
    intr << 15 | 8 | 2
}

/// Synthetic GP100-like table: GR on bit 12, LCE0..5 on bits 5, 6, 7, 10, 11, 13.
fn ptop() -> Vec<u32> {
    let mut t = std::vec![engine_type(0), data(0), enum_intr(12)];
    for (inst, intr) in [(0, 5), (1, 6), (2, 7), (3, 10), (4, 11), (5, 13)] {
        t.extend([engine_type(0x13), data(inst), enum_intr(intr)]);
    }
    // a non-engine record (type 0x0e, no interrupt) and padding
    t.extend([engine_type(0x0e), data(0), 2]);
    t.resize(64, 0);
    t
}

#[derive(Default)]
struct Mock {
    regs: HashMap<u32, u32>,
    writes: Vec<(u32, u32)>,
}

impl Mock {
    fn set(&mut self, a: u32, v: u32) {
        self.regs.insert(a, v);
    }
    fn wrote(&self, a: u32) -> Vec<u32> {
        self.writes
            .iter()
            .filter(|w| w.0 == a)
            .map(|w| w.1)
            .collect()
    }
}

impl Bar0 for Mock {
    fn rd(&mut self, a: u32) -> u32 {
        *self.regs.get(&a).unwrap_or(&0)
    }
    fn wr(&mut self, a: u32, v: u32) {
        self.writes.push((a, v));
        // write-1-to-clear sources
        if a == GR_NONSTALL_STATUS || (CE_INTR_STATUS..CE_INTR_STATUS + 9 * CE_STRIDE).contains(&a)
        {
            let cur = self.rd(a);
            self.regs.insert(a, cur & !v);
        }
    }
}

fn routing() -> Routing {
    let t = ptop();
    Routing::from_ptop(|i| t[i as usize], 0x07)
}

#[test]
fn ptop_decodes_gr_and_present_lces_only() {
    let r = routing();
    assert_eq!(r.gr_bit, 12);
    assert_eq!(&r.ce_bit[..4], &[5, 6, 7, u32::MAX]);
    assert!(r.ce_bit[3..].iter().all(|&b| b == u32::MAX));
    assert_eq!(r.nonstall_mask(), 1 << 12 | 1 << 5 | 1 << 6 | 1 << 7);
    assert_eq!(r.gr_stall_mask(), 1 << 12);
}

#[test]
fn ptop_all_ones_or_empty_decodes_nothing() {
    let r = Routing::from_ptop(|_| u32::MAX, 0x07);
    assert_eq!(r, Routing::NONE);
    assert_eq!(r.nonstall_mask(), 0);
    assert_eq!(r.gr_stall_mask(), 0);
    let r = Routing::from_ptop(|_| 0, 0x07);
    assert_eq!(r, Routing::NONE);
}

#[test]
fn top_clears_gr_and_ce_sources_and_reports_slots() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 12 | 1 << 6);
    m.set(GR_NONSTALL_STATUS, 2);
    m.set(CE_INTR_STATUS + CE_STRIDE, 2 | 1);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert!(t.claimed);
    assert_eq!(t.slots, 1 << SLOT_GR0 | 1 << slot_of_lce(1));
    assert_eq!(t.stuck, 0);
    assert_eq!(m.wrote(GR_NONSTALL_STATUS), [2]);
    // only the non-stall bit is cleared; the blocking-pipe bit belongs to the stall service
    assert_eq!(m.wrote(CE_INTR_STATUS + CE_STRIDE), [2]);
    assert_eq!(m.rd(CE_INTR_STATUS + CE_STRIDE), 1);
    assert!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL).is_empty());
    assert!(m.wrote(PMC_INTR_EN_CLEAR_STALL).is_empty());
    // the caller re-arms; top never does
    assert!(m.wrote(MSI_REARM).is_empty());
}

#[test]
fn top_masks_a_bit_whose_source_shows_nothing() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 7);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert!(t.claimed);
    assert_eq!(t.slots, 0);
    assert_eq!(t.stuck, 1 << 7);
    assert_eq!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL), [1 << 7]);
}

#[test]
fn top_ignores_bits_outside_the_mask_and_unclaimed_interrupts() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 10 | 1 << 12);
    m.set(GR_NONSTALL_STATUS, 2);
    // GR was masked earlier (stuck): only LCE bits enabled
    let t = top(&mut m, &r, 1 << 5 | 1 << 6 | 1 << 7, 0);
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn top_masks_our_stall_bit_for_the_thread_and_foreign_ones_for_good() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12 | 1 << 8 | 1 << 24);
    m.set(PMC_INTR_EN_STALL, 1 << 12 | 1 << 8);
    let t = top(&mut m, &r, r.nonstall_mask(), r.gr_stall_mask());
    assert!(t.claimed && t.stall);
    assert_eq!(t.foreign, 1 << 8);
    assert_eq!(m.wrote(PMC_INTR_EN_CLEAR_STALL), [1 << 12, 1 << 8]);
}

#[test]
fn top_stall_bit_is_seen_even_when_the_enable_does_not_read_back() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12);
    let t = top(&mut m, &r, 0, r.gr_stall_mask());
    assert!(t.stall);
    assert_eq!(t.foreign, 0);
}

#[test]
fn top_without_stall_service_leaves_a_pending_disabled_stall_bit_alone() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn top_on_a_lost_gpu_does_nothing() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, u32::MAX);
    m.set(PMC_INTR_EN_STALL, u32::MAX);
    m.set(PMC_INTR_NONSTALL, u32::MAX);
    let t = top(&mut m, &r, r.nonstall_mask(), r.gr_stall_mask());
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn storm_guard_trips_only_above_the_limit_inside_one_window() {
    let (mut s, mut c) = (0u64, 0u32);
    let t0 = 5_000_000_000u64;
    let mut tripped = false;
    for i in 0..STORM_LIMIT {
        let (ns, nc, trip) = storm_tick(s, c, t0 + u64::from(i));
        s = ns;
        c = nc;
        tripped |= trip;
    }
    assert!(!tripped);
    assert_eq!(c, STORM_LIMIT);
    let (_, _, trip) = storm_tick(s, c, t0 + STORM_WINDOW_NS - 1);
    assert!(trip);
    // a new window starts the count again
    let (ns, nc, trip) = storm_tick(s, c, t0 + STORM_WINDOW_NS);
    assert_eq!((ns, nc, trip), (t0 + STORM_WINDOW_NS, 1, false));
    // a clock going backwards never trips
    assert_eq!(storm_tick(t0, 10, t0 - 1), (t0 - 1, 1, false));
}

#[test]
fn stall_guard_has_its_own_lower_limit() {
    let (mut s, mut c) = (0u64, 0u32);
    let mut trips = 0;
    for i in 0..=STALL_LIMIT {
        let (ns, nc, trip) = stall_tick(s, c, 1_000 + u64::from(i));
        s = ns;
        c = nc;
        trips += u32::from(trip);
    }
    assert_eq!(trips, 1);
    const { assert!(STALL_LIMIT < STORM_LIMIT) };
}

#[test]
fn packing() {
    assert_eq!(pack_source_enables(2, [7, 0x1ff, 0]), 0x00ff_0702);
    assert_eq!(pack_seen(0b1011, 70_000), 0xffff_000b);
}

/// `NV_PMC_INTR(0)` reads come from a script (the last value repeats); writes are recorded.
struct Script {
    stall: Vec<u32>,
    reads: usize,
    writes: Vec<(u32, u32)>,
}

impl Script {
    fn new(stall: &[u32]) -> Self {
        Self {
            stall: stall.to_vec(),
            reads: 0,
            writes: Vec::new(),
        }
    }
    fn wrote(&self) -> Vec<(u32, u32)> {
        self.writes.clone()
    }
}

impl Bar0 for Script {
    fn rd(&mut self, a: u32) -> u32 {
        assert_eq!(a, PMC_INTR_STALL);
        let v = self.stall[self.reads.min(self.stall.len() - 1)];
        self.reads += 1;
        v
    }
    fn wr(&mut self, a: u32, v: u32) {
        self.writes.push((a, v));
    }
}

const GR: u32 = 1 << 12;

#[test]
fn rearm_enables_the_stall_bit_after_one_clean_service() {
    let mut io = Script::new(&[0, 0]);
    let mut n = 0;
    let r = service_and_rearm(&mut io, GR, STALL_REARM_ROUNDS, |_| n += 1);
    assert_eq!(
        r,
        Rearm {
            enabled: true,
            services: 1,
            races: 0
        }
    );
    assert_eq!(n, 1);
    assert_eq!(io.wrote(), [(PMC_INTR_EN_SET_STALL, GR)]);
}

#[test]
fn rearm_services_a_trap_that_arrived_after_the_service_instead_of_parking_it() {
    // The latch of report 34: the next software-method trap is pending (masked) when the
    // thread looks. It must be serviced and the bit enabled, not left masked for good.
    let mut io = Script::new(&[GR, 0, 0]);
    let mut n = 0;
    let r = service_and_rearm(&mut io, GR, STALL_REARM_ROUNDS, |_| n += 1);
    assert_eq!(
        r,
        Rearm {
            enabled: true,
            services: 2,
            races: 1
        }
    );
    assert_eq!(n, 2);
    assert_eq!(io.wrote(), [(PMC_INTR_EN_SET_STALL, GR)]);
}

#[test]
fn rearm_takes_back_a_trap_that_raced_the_enable() {
    let mut io = Script::new(&[0, GR, 0, 0]);
    let r = service_and_rearm(&mut io, GR, STALL_REARM_ROUNDS, |_| {});
    assert_eq!(
        r,
        Rearm {
            enabled: true,
            services: 2,
            races: 1
        }
    );
    assert_eq!(
        io.wrote(),
        [
            (PMC_INTR_EN_SET_STALL, GR),
            (PMC_INTR_EN_CLEAR_STALL, GR),
            (PMC_INTR_EN_SET_STALL, GR),
        ]
    );
}

#[test]
fn rearm_gives_up_masked_after_the_round_limit() {
    let mut io = Script::new(&[GR]);
    let mut n = 0;
    let r = service_and_rearm(&mut io, GR, STALL_REARM_ROUNDS, |_| n += 1);
    assert!(!r.enabled);
    assert_eq!(r.services, STALL_REARM_ROUNDS);
    assert_eq!(r.races, STALL_REARM_ROUNDS);
    assert_eq!(n, STALL_REARM_ROUNDS);
    // the bit was never enabled while it was pending
    assert!(io.wrote().is_empty());
}

#[test]
fn rearm_ignores_other_pending_stall_bits() {
    let mut io = Script::new(&[1 << 8 | 1 << 30]);
    let r = service_and_rearm(&mut io, GR, STALL_REARM_ROUNDS, |_| {});
    assert!(r.enabled);
    assert_eq!((r.services, r.races), (1, 0));
}

#[test]
fn rearm_without_a_stall_bit_or_on_a_lost_gpu() {
    let mut io = Script::new(&[GR]);
    let mut n = 0;
    assert_eq!(
        service_and_rearm(&mut io, 0, 4, |_| n += 1),
        Rearm::default()
    );
    assert_eq!(n, 0);
    assert!(io.wrote().is_empty());
    let mut io = Script::new(&[u32::MAX]);
    let r = service_and_rearm(&mut io, GR, 4, |_| {});
    assert!(r.enabled);
    assert_eq!(r.services, 1);
}

#[test]
fn first_park_packing() {
    assert_eq!(pack_first_park(5, false), 5);
    assert_eq!(pack_first_park(0x1_2345, true), 0x1_ffff);
}

#[test]
fn parked_ms_from_the_park_to_the_kick() {
    let t0 = 7_000_000_000u64;
    assert_eq!(parked_ms(t0, t0 + 1_000_999_999), 1000);
    assert_eq!(parked_ms(t0, t0), 0);
    // no park time, a clock going backwards, a park older than u32 ms
    assert_eq!(parked_ms(0, t0), 0);
    assert_eq!(parked_ms(t0, t0 - 1), 0);
    assert_eq!(parked_ms(1, u64::MAX), u32::MAX);
}

#[test]
fn every_park_and_kick_note_stops_at_the_cap() {
    let mut taken = 0u32;
    let mut notes = 0;
    for _ in 0..EVERY_NOTE_CAP + 10 {
        if let Some(n) = note_take(taken) {
            taken = n;
            notes += 1;
        }
    }
    assert_eq!((notes, taken), (EVERY_NOTE_CAP, EVERY_NOTE_CAP));
    assert_eq!(note_take(u32::MAX), None);
    const { assert!(note::KICK != note::PARK && note::KICK > note::FIRST_PARK) };
}
