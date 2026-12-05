extern crate std;
use super::*;
use std::vec;

#[test]
fn registers_are_nvgpus_idle_counts() {
    assert_eq!(count_register(0), 0x10_a508);
    assert_eq!(count_register(3), 0x10_a538);
    assert_eq!(count_register(7), 0x10_a578);
    assert_eq!((COUNTERS[BASE], COUNTERS[GR]), (REFERENCE, 3));
    assert_eq!(ctrl_register(REFERENCE), 0x10_a52c);
    // The counters read are the ones stock programs (`gp100_replay::PMU_IDLE`), and the
    // reference, which stock does not touch at all.
    let stock = |register: u32| {
        super::super::gp100_replay::PMU_IDLE
            .iter()
            .any(|&(written, _)| written == register)
    };
    for counter in COUNTERS {
        let mask = 0x10_a504 + 16 * counter;
        assert_eq!(stock(mask), counter != REFERENCE);
    }
    assert!(!stock(ctrl_register(REFERENCE)));
}

#[test]
fn the_reference_is_set_only_on_an_unused_counter() {
    assert_eq!(reference_control(0), Some(3));
    assert_eq!(reference_control(3), Some(3));
    assert_eq!(reference_control(2), None);
    assert_eq!(reference_control(7), None);
    assert_eq!(reference_control(0xbadf_1100), None);
    assert_eq!(setup_note(15, true, Some(0)), 0x10f);
    assert_eq!(setup_note(15, false, Some(2)), 0x2_000f);
    assert_eq!(setup_note(14, false, None), 0xff_000e);
}

#[test]
fn deltas_wrap_at_31_bits() {
    let before = [0x7fff_fff0, 0, 10, 0, 0, 0, 0];
    let now = [0x10, 5, 10, 0, 0, 0, 0];
    assert_eq!(deltas(&before, &now), [0x20, 5, 0, 0, 0, 0, 0]);
}

#[test]
fn gpu_percent_is_gr_over_the_reference() {
    assert_eq!(gpu_pct(&[1000, 0, 500, 0, 0, 0, 0]), Some(50));
    assert_eq!(gpu_pct(&[1000, 0, 0, 0, 0, 0, 0]), Some(0));
    assert_eq!(gpu_pct(&[1000, 0, 1200, 0, 0, 0, 0]), Some(100));
    // to the nearest percent: run util3's steady load (99.997 %) reads 100
    assert_eq!(
        gpu_pct(&[574_367_250, 0, 574_348_770, 0, 0, 0, 0]),
        Some(100)
    );
    assert_eq!(gpu_pct(&[1000, 0, 994, 0, 0, 0, 0]), Some(99));
    assert_eq!(gpu_pct(&[0, 0, 500, 0, 0, 0, 0]), None);
    // utilization.memory: counter 4 over the same reference.
    assert_eq!(
        (COUNTERS[MEM], count_register(COUNTERS[MEM])),
        (4, 0x10_a548)
    );
    assert_eq!(mem_pct(&[1000, 0, 900, 610, 0, 0, 0]), Some(61));
    assert_eq!(mem_pct(&[1000, 0, 900, 4, 0, 0, 0]), Some(0));
    assert_eq!(mem_pct(&[0, 0, 900, 610, 0, 0, 0]), None);
}

#[test]
fn utilization_v2_answer_words_are_nvidias() {
    assert_eq!(util_v2_extra(UTIL_V2_GPU), Some((40, 20)));
    assert_eq!(util_v2_extra(UTIL_V2_FB), Some((58, 29)));
    assert_eq!(util_v2_extra(1), None);
    assert_eq!(
        (UTIL_V2_GPU, UTIL_V2_FB, UTIL_V2_PERIOD_US),
        (0x1000, 0x10, 167_000)
    );
}

#[test]
fn the_reader_needs_two_reads_and_restarts_after_a_failed_one() {
    let mut reader = Reader::NEW;
    let a = [100, 0, 50, 0, 0, 0, 0];
    let b = [300, 0, 150, 0, 0, 0, 0];
    const S: u64 = 1_000_000_000;
    assert_eq!(reader.read(Some(a), 10 * S), None);
    assert_eq!(
        reader.read(Some(b), 11 * S),
        Some([200, 0, 100, 0, 0, 0, 0])
    );
    assert_eq!(reader.read(None, 12 * S), None);
    assert_eq!(reader.read(Some(a), 13 * S), None);
    assert!(reader.noted());
    for second in 14..34 {
        reader.read(Some(a), second * S);
    }
    assert!(!reader.noted() || reader.seconds.is_multiple_of(NOTE_EVERY_S));
}

#[test]
fn a_read_after_a_long_pause_starts_over() {
    const S: u64 = 1_000_000_000;
    let mut reader = Reader::NEW;
    let a = [100, 0, 50, 0, 0, 0, 0];
    let b = [300, 0, 150, 0, 0, 0, 0];
    assert_eq!(reader.read(Some(a), 10 * S), None);
    // 3 s still counts, more does not: the reference may have wrapped
    assert_eq!(
        reader.read(Some(b), 13 * S),
        Some([200, 0, 100, 0, 0, 0, 0])
    );
    assert_eq!(reader.read(Some(a), 13 * S + MAX_GAP_NS + 1), None);
    assert_eq!(
        reader.read(Some(b), 14 * S + MAX_GAP_NS),
        Some([200, 0, 100, 0, 0, 0, 0])
    );
}

#[test]
fn gpumon_answer_has_the_controls_layout() {
    assert_eq!(PARAMS_BYTES, 55_888);
    let mut ring = Ring::NEW;
    ring.push(1_000_000_000, 87);
    ring.push(2_000_000_000, 150);
    let mut params = vec![0xa5u8; PARAMS_BYTES];
    assert!(gpumon_samples(&ring, &mut params));
    let word = |at: usize| u32::from_le_bytes(params[at..at + 4].try_into().unwrap());
    assert_eq!(params[0], SAMPLE_TYPE);
    assert_eq!(word(4), (SAMPLES * SAMPLE_BYTES) as u32);
    assert_eq!((word(8), word(12)), (2, 2));
    let first = HEADER_BYTES;
    assert_eq!(
        u64::from_le_bytes(params[first..first + 8].try_into().unwrap()),
        1_000_000_000
    );
    assert_eq!(word(first + 8), 0); // fb: not known
    assert_eq!(word(first + 8 + ENGINE_BYTES), 8700); // gr
    assert_eq!(word(first + 8 + 8), PID_INVALID);
    // Clamped to 100 %.
    assert_eq!(word(first + SAMPLE_BYTES + 8 + ENGINE_BYTES), 10_000);
    // An empty slot: util 0, no timestamp.
    let empty = HEADER_BYTES + 5 * SAMPLE_BYTES;
    assert_eq!(word(empty), 0);
    assert_eq!(word(empty + 8 + ENGINE_BYTES), 0);
    assert!(!gpumon_samples(&ring, &mut params[..100]));
}

#[test]
fn the_ring_keeps_the_last_72_seconds() {
    let mut ring = Ring::NEW;
    for second in 0..100u64 {
        ring.push(second * SAMPLE_NS, 50);
    }
    assert_eq!(ring.len(), SAMPLES);
    // The newest sample (slot 99 % 72 = 27) carries its own time, older ones one second less each.
    assert_eq!(ring.stamp(27), 99 * SAMPLE_NS);
    assert_eq!(ring.stamp(28), 28 * SAMPLE_NS);
    assert_eq!(ring.stamp(0), 72 * SAMPLE_NS);
    let mut params = vec![0u8; PARAMS_BYTES];
    gpumon_samples(&ring, &mut params);
    let tracker = u32::from_le_bytes(params[12..16].try_into().unwrap());
    assert_eq!(tracker as usize, 100 % SAMPLES);
    ring.clear();
    assert!(ring.is_empty());
}
