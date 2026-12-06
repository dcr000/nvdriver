//! Free list for the 4 KiB pages of the legacy internal VRAM arena.
//!
//! The arena (`alloc_vram` in the kernel's `rmapi_engine.rs`) is a bump allocator that only
//! moves down. Channel instance blocks and group method buffers are single 4 KiB pages with a
//! clear owner; once the owner's teardown has proven that the GPU can no longer reach a page,
//! the engine pushes it here, and the next instance or method-buffer allocation takes it back
//! before it moves the cursor.
//!
//! The list only does bookkeeping. It never touches the page. The caller zeroes a page it
//! takes, exactly as it zeroes a fresh arena page.
//!
//! Rules this type enforces:
//! - Every page belongs to one activation (`epoch`, never 0). A push or a pop with another
//!   epoch is refused, and [`PageFreeList::open`] (a new activation) or
//!   [`PageFreeList::close`] (teardown) empties the list. The epoch of a push must be the
//!   activation the page was *allocated* in, recorded by its owner (the channel table keeps it
//!   next to the instance block and the method buffers, `Engine::arena_epoch`); only then is a
//!   page of an earlier arena, released after a re-activation, refused instead of handed out
//!   a second time.
//! - A page must be page aligned and lie in the part of the arena already handed out:
//!   `[cursor, top)` with `cursor >= floor`.
//! - The same page twice is refused (double free).
//! - The list has a fixed capacity ([`CAPACITY`] pages). A push into a full list is refused and
//!   counted; the caller then leaks the page exactly as before this list existed. The push never
//!   allocates, so it cannot fail in any other way.

/// Size of one arena page.
pub const PAGE: u64 = 0x1000;

/// Pages the list can hold: 4 MiB of arena, 4 KiB of bookkeeping (page numbers as `u32`).
pub const CAPACITY: usize = 1024;

/// The counters are reported for the first event and then every this many events.
pub const NOTE_STEP: u32 = 256;

/// Why a push was refused. The page is then not reused (leaked as before).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// No activation is open (before the first one, after teardown, or a non-legacy engine).
    Closed,
    /// The page belongs to another activation.
    Epoch,
    /// Not a multiple of [`PAGE`].
    Misaligned,
    /// Outside `[cursor, top)` of the open arena.
    OutOfArena,
    /// Already in the list.
    Twice,
    /// The list holds [`CAPACITY`] pages.
    Full,
}

/// Totals of one activation, in pages.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Pages pushed (given back after a proven teardown).
    pub freed: u32,
    /// Pages handed out again.
    pub reused: u32,
    /// Pages not given back because the teardown could not prove the GPU no longer reaches them.
    pub leaked: u32,
    /// Pages a push refused (full list, or a page the list would not take).
    pub dropped: u32,
}

/// The free list of one engine.
pub struct PageFreeList {
    /// Page numbers (`address >> 12`) of `[0, len)`.
    frames: [u32; CAPACITY],
    len: usize,
    /// Activation the list belongs to; 0 = closed.
    epoch: u32,
    floor: u64,
    top: u64,
    counts: Counts,
}

impl Default for PageFreeList {
    fn default() -> Self {
        Self::new()
    }
}

impl PageFreeList {
    /// A closed, empty list. `const` so it can live in a static without a stack copy.
    pub const fn new() -> Self {
        Self {
            frames: [0; CAPACITY],
            len: 0,
            epoch: 0,
            floor: 0,
            top: 0,
            counts: Counts {
                freed: 0,
                reused: 0,
                leaked: 0,
                dropped: 0,
            },
        }
    }

    /// A new activation of the arena `[floor, top)`: the list is emptied and the counters
    /// restart. `epoch` 0 leaves the list closed. Works in place (no stack copy of the array).
    pub fn open(&mut self, epoch: u32, floor: u64, top: u64) {
        self.len = 0;
        self.epoch = if floor < top { epoch } else { 0 };
        self.floor = floor;
        self.top = top;
        self.counts = Counts::default();
    }

    /// Teardown: the list is emptied and refuses everything until the next [`Self::open`].
    /// The counters stay readable for the teardown notes.
    pub fn close(&mut self) {
        self.len = 0;
        self.epoch = 0;
        self.floor = 0;
        self.top = 0;
    }

    pub const fn is_open(&self) -> bool {
        self.epoch != 0
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub const fn counts(&self) -> Counts {
        self.counts
    }

    /// Gives back `page` of activation `epoch`; `cursor` is the arena's current cursor (every
    /// page handed out lies in `[cursor, top)`). On `Err` the page is not kept and counts as
    /// dropped.
    pub fn push(&mut self, epoch: u32, page: u64, cursor: u64) -> Result<(), Refused> {
        let checked = self.check(epoch, page, cursor);
        match checked {
            Ok(frame) => {
                self.frames[self.len] = frame;
                self.len += 1;
                self.counts.freed = self.counts.freed.saturating_add(1);
                Ok(())
            }
            Err(why) => {
                self.counts.dropped = self.counts.dropped.saturating_add(1);
                Err(why)
            }
        }
    }

    fn check(&self, epoch: u32, page: u64, cursor: u64) -> Result<u32, Refused> {
        if self.epoch == 0 {
            return Err(Refused::Closed);
        }
        if epoch != self.epoch {
            return Err(Refused::Epoch);
        }
        if page & (PAGE - 1) != 0 {
            return Err(Refused::Misaligned);
        }
        let low = if cursor > self.floor {
            cursor
        } else {
            self.floor
        };
        let in_arena = page >= low && page.checked_add(PAGE).is_some_and(|end| end <= self.top);
        let frame = page >> 12;
        if !in_arena || frame > u64::from(u32::MAX) {
            return Err(Refused::OutOfArena);
        }
        let frame = frame as u32;
        if self.frames[..self.len].contains(&frame) {
            return Err(Refused::Twice);
        }
        if self.len == CAPACITY {
            return Err(Refused::Full);
        }
        Ok(frame)
    }

    /// Takes the page given back last (LIFO), or `None` when the list is empty or `epoch` is
    /// not the open activation. A wrong epoch also empties the list.
    pub fn pop(&mut self, epoch: u32) -> Option<u64> {
        if self.epoch == 0 || epoch != self.epoch {
            self.len = 0;
            return None;
        }
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        let page = u64::from(self.frames[self.len]) << 12;
        // Defence in depth: only pages that passed `check` for this arena are stored.
        if page < self.floor || page.saturating_add(PAGE) > self.top {
            self.len = 0;
            return None;
        }
        self.counts.reused = self.counts.reused.saturating_add(1);
        Some(page)
    }

    /// Counts `pages` that an unproven teardown keeps out of the list.
    pub fn leak(&mut self, pages: u32) {
        self.counts.leaked = self.counts.leaked.saturating_add(pages);
    }
}

/// What a multi-step arena allocation does with the pages it already took when a later step
/// fails. See [`rollback`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rollback {
    /// Put the cursor back to this value: every page of the call comes back.
    Restore(u64),
    /// Leave the cursor where it is; this many pages of the call stay out of use (leaked).
    Leak(u32),
}

/// The rollback of one call that takes several pieces from the top-down arena cursor.
/// `saved`: the cursor before the call's first take; `left`: the cursor right after the call's
/// last successful take (`saved` if none); `now`: the cursor when the failure is handled.
///
/// The cursor goes back to `saved` only when nothing moved it since the call's last take
/// (`now == left`). Otherwise another allocator took pages below the call's pieces in between
/// (the stock-UVM interface entry points and the RM ioctls hold different mutexes), restoring
/// `saved` would hand those pages out a second time, and the call's pieces `[left, saved)`
/// are left unused instead.
pub const fn rollback(saved: u64, left: u64, now: u64) -> Rollback {
    if now == left {
        return Rollback::Restore(saved);
    }
    let pages = saved.saturating_sub(left) / PAGE;
    Rollback::Leak(if pages > u32::MAX as u64 {
        u32::MAX
    } else {
        pages as u32
    })
}

/// One cached per-group GR context buffer of the legacy engine (`LiveEngine::tsg_gr_ctxs` in
/// the kernel): a copy of the golden context in arena VRAM, several MiB, pointed at by the
/// instance blocks of the group's channels (WFI_PTR).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GrCtxSlot {
    /// In use by `group_id`.
    pub active: bool,
    pub group_id: u32,
    /// The buffer, 0 when the slot has none (yet).
    pub vram: u64,
    /// Kept out of use: its group's teardown could not prove that no channel of the group can
    /// still reach the buffer (FECS could still save a context into it). Never handed out
    /// again in this activation; the slot table is rebuilt at the next one.
    pub kept: bool,
}

/// The slot a new group's GR context takes: a free slot that already has a buffer first, else
/// any free slot; a kept slot never. `None`: the caller adds a slot (its existing path, which
/// can fail cleanly).
pub fn gr_ctx_slot_to_take(slots: &[GrCtxSlot]) -> Option<usize> {
    let free = |s: &GrCtxSlot| !s.active && !s.kept;
    slots
        .iter()
        .position(|s| free(s) && s.vram != 0)
        .or_else(|| slots.iter().position(free))
}

/// A group's teardown: its active slots become free when `reusable`, else kept. Returns the
/// number of slots kept.
pub fn gr_ctx_release(slots: &mut [GrCtxSlot], group: u32, reusable: bool) -> u32 {
    let mut kept = 0u32;
    for slot in slots.iter_mut() {
        if slot.active && slot.group_id == group {
            slot.active = false;
            if !reusable {
                slot.kept = true;
                kept = kept.saturating_add(1);
            }
        }
    }
    kept
}

/// Whether a counter that went from `before` to `after` should be reported: the first event
/// and each new multiple of [`NOTE_STEP`].
pub const fn note_due(before: u32, after: u32) -> bool {
    after > before && (before == 0 || before / NOTE_STEP != after / NOTE_STEP)
}

#[cfg(test)]
#[path = "arena_pages_tests.rs"]
mod tests;
