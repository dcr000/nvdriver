//! GP100 (Tesla P100): the VRAM snapshot restore at the end of a signed runtime, and the wait the
//! runtime stop gives it (issue 141).
//!
//! At first open the GP100 path reads the whole range it is about to use, from the WPR shadow up
//! to the end of the scratch graphics area, through the PRAMIN window one word at a time
//! (`gp107_firmware.rs`, `ActiveAcrCycle::prepare`), and at the end writes it back and reads it
//! back (`restore_acr_transaction`). The range is 11.98 MiB without the PMU RTOS and 15.79 MiB
//! with it. The ACR firmware (WPR), the PMU RTOS (its surface), FECS and GR (context images,
//! golden global buffers), the host (USERD, runlists, MMU fault buffers) and the runtime's own
//! clients may write anywhere in most of it, so the whole range is written back. The check after
//! the write is what took most of the time behind a slow root complex (a read is a non-posted
//! PCIe request, 6 to 8 us there): `sparse_words` keeps every word of the first and last 4 KiB
//! and one word of every 4 KiB page between, and every word of a range under 64 KiB.
//!
//! `STOP_WAIT_MS` is the runtime stop's wait on GP100 (`gpu_owner.c`
//! `NV_RS_GP100_RUNTIME_STOP_WAIT_MS`): the 10 s every Pascal runtime gets, plus the restore at
//! `SLOW_ACCESS_NS` per register access with a quarter on top.

/// Bytes of one page: the sparse check reads at least one word in each.
pub const PAGE_BYTES: usize = 0x1000;
const PAGE_WORDS: usize = PAGE_BYTES / 4;
/// A range under this many bytes is checked word for word.
pub const FULL_CHECK_BELOW: usize = 0x1_0000;
/// The PRAMIN window: moving it costs one register write and one read back
/// (`gp107_firmware.rs` `Aperture::register`).
pub const WINDOW_BYTES: u64 = 0x1_0000;

/// The word indices (of 4 bytes, from the start of the range) the sparse check reads, in
/// ascending order, each once: every word of a range under `FULL_CHECK_BELOW`; otherwise every
/// word of the first and of the last 4 KiB, and between them the word at offset `p mod 1024` of
/// page `p`, so the checked offset walks through every word position of a page while every page
/// is read at least once. Bytes past the last whole word are not part of any word.
pub fn sparse_words(bytes: usize) -> SparseWords {
    let words = bytes / 4;
    let (head, tail) = if bytes < FULL_CHECK_BELOW {
        (words, words)
    } else {
        (PAGE_WORDS, words - PAGE_WORDS)
    };
    SparseWords {
        next: 0,
        head,
        tail,
        words,
    }
}

/// Iterator of `sparse_words`.
#[derive(Clone, Debug)]
pub struct SparseWords {
    next: usize,
    head: usize,
    tail: usize,
    words: usize,
}

impl Iterator for SparseWords {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        let index = self.next;
        if index >= self.words {
            return None;
        }
        if index < self.head || index >= self.tail {
            self.next = index + 1;
            return Some(index);
        }
        // Between head and tail: the page after the one `index` is in, or the tail.
        let page = index / PAGE_WORDS;
        let pick = page * PAGE_WORDS + page % PAGE_WORDS;
        let chosen = if pick >= index && pick < self.tail {
            pick
        } else {
            let after = page + 1;
            let pick = after * PAGE_WORDS + after % PAGE_WORDS;
            if pick < self.tail {
                pick
            } else {
                self.tail
            }
        };
        self.next = chosen + 1;
        Some(chosen)
    }
}

/// How many words `sparse_words(bytes)` reads.
pub const fn sparse_word_count(bytes: usize) -> usize {
    let words = bytes / 4;
    if bytes < FULL_CHECK_BELOW {
        return words;
    }
    let tail = words - PAGE_WORDS;
    // Pages 1.. whose picked word lies before the tail; the page holding the tail start is read
    // through the tail.
    let mut middle = 0;
    let mut page = 1;
    while page * PAGE_WORDS + page % PAGE_WORDS < tail {
        middle += 1;
        page += 1;
    }
    2 * PAGE_WORDS + middle
}

/// PRAMIN window moves of one ascending pass over `bytes` from a window-aligned start.
pub const fn window_moves(bytes: u64) -> u64 {
    bytes.div_ceil(WINDOW_BYTES)
}

/// Register accesses of the GP100 restore of a `bytes` snapshot: every word written, the sparse
/// check read, and two passes of window moves (one write and one read back each).
pub const fn restore_accesses(bytes: u64) -> u64 {
    bytes / 4 + sparse_word_count(bytes as usize) as u64 + 2 * 2 * window_moves(bytes)
}

/// Register accesses of the restore as it was before the sparse check: every word written and
/// every word read back.
pub const fn full_restore_accesses(bytes: u64) -> u64 {
    2 * (bytes / 4) + 2 * 2 * window_moves(bytes)
}

/// The slowest register access the stop's wait is sized for: a BAR0 read behind the slow root
/// complex of issue 141 took 6 to 8 us.
pub const SLOW_ACCESS_NS: u64 = 8_000;
/// The runtime stop's wait on every other GPU, which already covers the rest of the stop.
pub const BASE_STOP_WAIT_MS: u64 = 10_000;
/// The largest snapshot the GP100 path takes: the 15.79 MiB of the PMU RTOS layout
/// (`gp107_firmware.rs` `GP100_ABOVE_SHADOW_MAX`, checked against this at build time) rounded up.
pub const SNAPSHOT_BYTES_MAX: u64 = 0x100_0000;

/// The runtime stop's wait for a restore of `bytes`: `BASE_STOP_WAIT_MS`, plus the restore's
/// accesses at `SLOW_ACCESS_NS` with a quarter on top, rounded up to whole seconds.
pub const fn stop_wait_ms(bytes: u64) -> u64 {
    let restore_ns = restore_accesses(bytes) * SLOW_ACCESS_NS;
    let restore_ms = (restore_ns + restore_ns / 4).div_ceil(1_000_000);
    (BASE_STOP_WAIT_MS + restore_ms).div_ceil(1_000) * 1_000
}

/// `NV_RS_GP100_RUNTIME_STOP_WAIT_MS` in `gpu_owner.c` (a test compares the two).
pub const STOP_WAIT_MS: u64 = stop_wait_ms(SNAPSHOT_BYTES_MAX);

#[cfg(test)]
#[path = "gp100_restore_tests.rs"]
mod tests;
