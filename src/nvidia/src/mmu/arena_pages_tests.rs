extern crate std;
use super::*;
use std::boxed::Box;

const MIB: u64 = 1024 * 1024;
// A 16 GiB P100 at today's layout: arena [fb - 512 MiB, fb - 128 MiB).
const FLOOR: u64 = 16 * 1024 * MIB - 512 * MIB;
const TOP: u64 = 16 * 1024 * MIB - 128 * MIB;

fn list() -> Box<PageFreeList> {
    let mut list = Box::new(PageFreeList::new());
    list.open(7, FLOOR, TOP);
    list
}

#[test]
fn reuse_order_is_last_in_first_out() {
    let mut l = list();
    let cursor = TOP - 16 * PAGE;
    for i in 1..=3 {
        assert_eq!(l.push(7, TOP - i * PAGE, cursor), Ok(()));
    }
    assert_eq!(l.len(), 3);
    assert_eq!(l.pop(7), Some(TOP - 3 * PAGE));
    assert_eq!(l.pop(7), Some(TOP - 2 * PAGE));
    assert_eq!(l.push(7, TOP - 9 * PAGE, cursor), Ok(()));
    assert_eq!(l.pop(7), Some(TOP - 9 * PAGE));
    assert_eq!(l.pop(7), Some(TOP - PAGE));
    assert_eq!(l.pop(7), None);
    assert_eq!(
        l.counts(),
        Counts {
            freed: 4,
            reused: 4,
            leaked: 0,
            dropped: 0
        }
    );
}

#[test]
fn double_free_is_refused_and_counted() {
    let mut l = list();
    let cursor = TOP - 4 * PAGE;
    assert_eq!(l.push(7, TOP - PAGE, cursor), Ok(()));
    assert_eq!(l.push(7, TOP - PAGE, cursor), Err(Refused::Twice));
    assert_eq!(l.len(), 1);
    assert_eq!(l.counts().dropped, 1);
    // Once handed out again, the page may come back once more.
    assert_eq!(l.pop(7), Some(TOP - PAGE));
    assert_eq!(l.push(7, TOP - PAGE, cursor), Ok(()));
}

#[test]
fn pages_outside_the_handed_out_arena_are_refused() {
    let mut l = list();
    let cursor = TOP - 4 * PAGE;
    // Not page aligned.
    assert_eq!(l.push(7, TOP - PAGE + 8, cursor), Err(Refused::Misaligned));
    // Below the cursor: never handed out.
    assert_eq!(l.push(7, cursor - PAGE, cursor), Err(Refused::OutOfArena));
    // At or above the top (the WPR shadow and the firmware area).
    assert_eq!(l.push(7, TOP, cursor), Err(Refused::OutOfArena));
    // Below the floor (user heap), even with a stale cursor below the floor.
    assert_eq!(l.push(7, FLOOR - PAGE, 0), Err(Refused::OutOfArena));
    assert_eq!(l.push(7, 0, 0), Err(Refused::OutOfArena));
    assert_eq!(l.push(7, !(PAGE - 1), 0), Err(Refused::OutOfArena));
    assert_eq!(l.len(), 0);
    assert_eq!(l.counts().dropped, 6);
    assert_eq!(l.push(7, FLOOR, FLOOR), Ok(()));
}

#[test]
fn restart_clears_and_old_epoch_is_never_served() {
    let mut l = list();
    let cursor = TOP - 4 * PAGE;
    assert_eq!(l.push(7, TOP - PAGE, cursor), Ok(()));
    assert_eq!(l.push(7, TOP - 2 * PAGE, cursor), Ok(()));
    // A push or pop with another epoch is refused.
    assert_eq!(l.push(8, TOP - 3 * PAGE, cursor), Err(Refused::Epoch));
    // A pop with a stale epoch serves nothing and empties the list.
    assert_eq!(l.pop(6), None);
    assert!(l.is_empty());
    assert_eq!(l.push(7, TOP - PAGE, cursor), Ok(()));
    // Teardown closes: nothing in, nothing out, counters still readable.
    l.close();
    assert!(!l.is_open());
    assert_eq!(l.pop(7), None);
    assert_eq!(l.push(7, TOP - 2 * PAGE, cursor), Err(Refused::Closed));
    assert_eq!(l.counts().freed, 3);
    // A new activation starts empty with fresh counters; the old epoch stays refused.
    l.open(9, FLOOR, TOP);
    assert!(l.is_empty());
    assert_eq!(l.counts(), Counts::default());
    assert_eq!(l.pop(7), None);
    assert_eq!(l.push(7, TOP - PAGE, cursor), Err(Refused::Epoch));
    assert_eq!(l.push(9, TOP - PAGE, cursor), Ok(()));
    assert_eq!(l.pop(9), Some(TOP - PAGE));
    // Epoch 0 or an empty arena keeps the list closed.
    l.open(0, FLOOR, TOP);
    assert_eq!(l.push(0, TOP - PAGE, cursor), Err(Refused::Closed));
    l.open(3, TOP, TOP);
    assert_eq!(l.push(3, TOP - PAGE, cursor), Err(Refused::Closed));
}

#[test]
fn capacity_is_bounded_and_overflow_is_dropped() {
    let mut l = list();
    let cursor = TOP - 2 * CAPACITY as u64 * PAGE;
    for i in 0..CAPACITY as u64 {
        assert_eq!(l.push(7, cursor + i * PAGE, cursor), Ok(()));
    }
    assert_eq!(l.len(), CAPACITY);
    assert_eq!(
        l.push(7, cursor + CAPACITY as u64 * PAGE, cursor),
        Err(Refused::Full)
    );
    assert_eq!(l.len(), CAPACITY);
    assert_eq!(l.counts().freed, CAPACITY as u32);
    assert_eq!(l.counts().dropped, 1);
    // A double free in a full list is still reported as a double free.
    assert_eq!(l.push(7, cursor, cursor), Err(Refused::Twice));
    assert!(l.pop(7).is_some());
    assert_eq!(l.push(7, cursor + CAPACITY as u64 * PAGE, cursor), Ok(()));
    assert!(core::mem::size_of::<PageFreeList>() <= 4 * 1024 + 64);
}

#[test]
fn leaks_are_counted_and_notes_follow_the_step() {
    let mut l = list();
    l.leak(2);
    l.leak(1);
    assert_eq!(l.counts().leaked, 3);
    assert!(note_due(0, 1));
    assert!(note_due(0, 2));
    assert!(!note_due(1, 2));
    assert!(!note_due(5, 5));
    assert!(note_due(255, 256));
    assert!(note_due(255, 257));
    assert!(!note_due(256, 257));
    assert!(note_due(511, 512));
}

/// The rollback of a multi-step take (`uvm_create_vas`, `uvm_bind_ce_channel`,
/// `alloc_uvm_pt_page`): the cursor goes back only when nothing else moved it since the
/// call's last take; otherwise the call's pages are leaked and nobody's page is handed out
/// twice.
#[test]
fn rollback_restores_only_an_untouched_cursor() {
    let saved = TOP - 16 * PAGE;
    // Two pages taken, nothing else moved the cursor: everything comes back.
    let left = saved - 2 * PAGE;
    assert_eq!(rollback(saved, left, left), Rollback::Restore(saved));
    // No page taken yet: restoring is a no-op.
    assert_eq!(rollback(saved, saved, saved), Rollback::Restore(saved));
    // Another allocator took a page below ours in between (the review's scenario): the cursor
    // stays, our two pages stay out of use.
    assert_eq!(rollback(saved, left, left - PAGE), Rollback::Leak(2));
    // A page given back above us in between (a moved cursor of any kind) also keeps it.
    assert_eq!(rollback(saved, left, left + PAGE), Rollback::Leak(2));
    // Nothing of ours to leak: the cursor just stays.
    assert_eq!(rollback(saved, saved, saved - PAGE), Rollback::Leak(0));
    // Alignment gaps inside the call's range count as pages too; huge ranges saturate.
    assert_eq!(
        rollback(saved, saved - 0x4000 - 0x1000, 0),
        Rollback::Leak(5)
    );
    assert_eq!(rollback(u64::MAX, 0, 1), Rollback::Leak(u32::MAX));
}

fn slot(active: bool, group_id: u32, vram: u64) -> GrCtxSlot {
    GrCtxSlot {
        active,
        group_id,
        vram,
        kept: false,
    }
}

/// Review F3: the GR context buffer of a group whose teardown was not proven is kept out of
/// use; a proven teardown frees it for the next group, as before.
#[test]
fn gr_context_of_an_unproven_group_is_never_taken_again() {
    let mut slots = [slot(true, 3, 0x10_0000), slot(true, 4, 0x20_0000)];
    assert_eq!(gr_ctx_slot_to_take(&slots), None);
    // Proven: the slot is free and its buffer is taken next (as before).
    assert_eq!(gr_ctx_release(&mut slots, 3, true), 0);
    assert_eq!(gr_ctx_slot_to_take(&slots), Some(0));
    // Not proven: kept, counted, never taken.
    assert_eq!(gr_ctx_release(&mut slots, 4, false), 1);
    assert!(slots[1].kept && !slots[1].active);
    assert_eq!(gr_ctx_slot_to_take(&slots), Some(0));
    slots[0].active = true;
    slots[0].group_id = 5;
    // Every slot busy or kept: no slot, so the caller takes its add-a-slot path (which fails
    // cleanly when it cannot grow) instead of reusing the kept buffer.
    assert_eq!(gr_ctx_slot_to_take(&slots), None);
    // A kept slot is not freed again by a later release of the same group id.
    assert_eq!(gr_ctx_release(&mut slots, 4, true), 0);
    assert!(slots[1].kept);
    assert_eq!(gr_ctx_slot_to_take(&slots), None);
    // A free slot with a buffer wins over an empty one; an empty free slot is still taken.
    let slots = [slot(false, 0, 0), slot(false, 0, 0x30_0000)];
    assert_eq!(gr_ctx_slot_to_take(&slots), Some(1));
    let slots = [slot(false, 0, 0)];
    assert_eq!(gr_ctx_slot_to_take(&slots), Some(0));
    assert_eq!(gr_ctx_slot_to_take(&[]), None);
}
