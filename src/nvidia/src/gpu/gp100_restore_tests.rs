extern crate std;

use super::*;
use std::vec::Vec;

/// The snapshot of the GP100 layout without the PMU RTOS: 0x40000 in-place WPR, 0x10000 ACR
/// code, 6 instance pages, then the 0xba4000 scratch graphics area.
const SNAPSHOT_PLAIN: u64 = 0xbf_a000;
/// With the PMU RTOS: 2 x 1 MiB, ACR code, 8 instance pages, the PMU's 7 pages and its surface
/// rounded to pages, then the scratch area.
const SNAPSHOT_RTOS: u64 = 0xfc_b000;

#[test]
fn a_range_under_64_kib_is_checked_word_for_word() {
    for bytes in [0, 4, 0x1000, 0x2000, 0xfffc] {
        let words: Vec<usize> = sparse_words(bytes).collect();
        assert_eq!(words, (0..bytes / 4).collect::<Vec<_>>(), "{bytes:#x}");
        assert_eq!(sparse_word_count(bytes), bytes / 4);
    }
    // A trailing partial word is not read.
    assert_eq!(sparse_words(7).collect::<Vec<_>>(), [0]);
}

#[test]
fn from_64_kib_the_check_reads_head_tail_and_one_word_per_page() {
    let bytes = 0x1_0000;
    let words: Vec<usize> = sparse_words(bytes).collect();
    let mut expected: Vec<usize> = (0..1024).collect();
    expected.extend((1..15).map(|page| page * 1024 + page));
    expected.extend(15 * 1024..16 * 1024);
    assert_eq!(words, expected);
    assert_eq!(sparse_word_count(bytes), expected.len());
}

/// Ascending, each word once, inside the range, every word of the first and last 4 KiB, at least
/// one word in every 4 KiB page, and as many as `sparse_word_count` says.
fn check_shape(bytes: usize) {
    let words: Vec<usize> = sparse_words(bytes).collect();
    let total = bytes / 4;
    assert!(words.windows(2).all(|pair| pair[0] < pair[1]), "{bytes:#x}");
    assert!(words.iter().all(|&word| word < total));
    assert_eq!(words.len(), sparse_word_count(bytes), "{bytes:#x}");
    let head = 1024.min(total);
    assert_eq!(&words[..head], &(0..head).collect::<Vec<_>>()[..]);
    let tail = total.saturating_sub(1024);
    assert_eq!(
        &words[words.len() - (total - tail)..],
        &(tail..total).collect::<Vec<_>>()[..]
    );
    let pages = total.div_ceil(1024);
    let mut seen = std::vec![false; pages];
    for &word in &words {
        seen[word / 1024] = true;
    }
    assert!(seen.iter().all(|&page| page), "{bytes:#x}");
}

#[test]
fn every_page_is_read_for_the_gp100_snapshots_and_odd_sizes() {
    for bytes in [
        0x1_0000,
        0x1_0004,
        0x1_0ffc,
        0x1_1000,
        0x40_0000 + 0x800,
        0x40_0000 + 3 * 1024 * 4 + 1022 * 4,
        SNAPSHOT_PLAIN as usize,
        SNAPSHOT_RTOS as usize,
        SNAPSHOT_BYTES_MAX as usize,
    ] {
        check_shape(bytes);
    }
}

/// Page 1 and page 1025 are read at their word 1, page 1023 at its last word, so the checked offset walks through the page.
#[test]
fn the_checked_offset_walks_through_the_page() {
    let words: Vec<usize> = sparse_words(SNAPSHOT_PLAIN as usize).collect();
    assert!(words.contains(&(1024 + 1)));
    assert!(words.contains(&(1023 * 1024 + 1023)));
    assert!(words.contains(&(1024 * 1024)));
    assert!(words.contains(&(1025 * 1024 + 1)));
}

#[test]
fn the_access_counts_of_the_two_gp100_layouts() {
    // 3066 pages: 2048 + 3064; 192 window moves per pass.
    assert_eq!(sparse_word_count(SNAPSHOT_PLAIN as usize), 5112);
    assert_eq!(window_moves(SNAPSHOT_PLAIN), 192);
    assert_eq!(full_restore_accesses(SNAPSHOT_PLAIN), 2 * 3_139_584 + 768);
    assert_eq!(restore_accesses(SNAPSHOT_PLAIN), 3_139_584 + 5112 + 768);
    // 4043 pages: 2048 + 4041; 253 window moves per pass.
    assert_eq!(sparse_word_count(SNAPSHOT_RTOS as usize), 6089);
    assert_eq!(window_moves(SNAPSHOT_RTOS), 253);
    assert_eq!(full_restore_accesses(SNAPSHOT_RTOS), 2 * 4_140_032 + 1012);
    assert_eq!(restore_accesses(SNAPSHOT_RTOS), 4_140_032 + 6089 + 1012);
    const { assert!(SNAPSHOT_RTOS <= SNAPSHOT_BYTES_MAX && SNAPSHOT_PLAIN <= SNAPSHOT_BYTES_MAX) };
}

#[test]
fn the_stop_wait_covers_the_largest_restore_at_8_us_per_access() {
    // 4194304 writes + 6142 reads + 1024 window accesses = 4201470 at 8 us is 33.6 s, 42.0 s
    // with a quarter on top, plus the 10 s base: 53 s in whole seconds.
    assert_eq!(restore_accesses(SNAPSHOT_BYTES_MAX), 4_201_470);
    assert_eq!(STOP_WAIT_MS, 53_000);
    let restore_ms = restore_accesses(SNAPSHOT_BYTES_MAX) * SLOW_ACCESS_NS / 1_000_000;
    assert!(STOP_WAIT_MS >= BASE_STOP_WAIT_MS + restore_ms * 5 / 4);
    // A wait, never more than a minute: still bounded.
    const { assert!(STOP_WAIT_MS <= 60_000) };
    // A small restore keeps at least the base.
    assert_eq!(stop_wait_ms(0), BASE_STOP_WAIT_MS);
}

/// The C side uses the same number.
#[test]
fn gpu_owner_c_uses_the_computed_stop_wait() {
    let owner = include_str!("../../../../kernel-open/nvidia/gpu_owner.c");
    let line = std::format!("#define NV_RS_GP100_RUNTIME_STOP_WAIT_MS {STOP_WAIT_MS}");
    assert!(owner.contains(&line), "{line}");
}
