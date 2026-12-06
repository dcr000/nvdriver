//! GP100 (Tesla P100): idle clocks under the clock plan (`gp100_pmu_idle_s`).
//!
//! NVIDIA's driver idles a P100 at 405 MHz (its first point, the plan's rung 0, 810000 kHz of
//! the doubled GPC clock). With `gp100_pmu_idle_s` seconds without work, the hold tick lowers
//! the target to rung 0 through the application clock limit's own move (`target_limit`, the
//! lower of the two), and raises it again as soon as work is seen.
//!
//! The signal is read only, from three public sources:
//! - `NV_PTOP_DEVICE_INFO` (0x22700, 64 words): the engines' FIFO engine ids, as Linux's
//!   nouveau reads them (`nvkm/subdev/top/gk104.c`, `gk104_top_parse`: an ENUM word, bits 1:0
//!   = 2, with bit 5 set carries the engine id in bits 29:26). `engine_mask`.
//! - `NV_PFIFO_ENGINE_STATUS(i)` (0x2640 + 8 i): bit 31 `ENGINE` (0 idle, 1 busy) and bit 15
//!   `CTXSW` (a context switch in progress), from NVIDIA's open-gpu-doc
//!   `manuals/volta/gv100/dev_fifo.ref.txt` and nouveau's `gk104_engn_status`
//!   (`nvkm/engine/fifo/gk104.c`; nouveau's GP100 FIFO uses these gk104 engine functions).
//! - `0x40060c` bit 0 (GR busy), read after `0x400700`, as nouveau's `gf100_gr_wait_idle`
//!   (`nvkm/engine/gr/gf100.c`) does to make `0x2640` up to date.
//!
//! An engine counts as working while its busy bit or its context switch bit is set; a read
//! that fails, a PRI error word (0xbadf....) or an all-ones word counts as work too (unknown is
//! never idle). A loaded model server that waits has channels and a resident context but no
//! engine busy: idle. A long kernel with no new submissions keeps GR busy: never idle.

/// `NV_PTOP_DEVICE_INFO`, 64 words.
pub const DEVICE_INFO: u32 = 0x2_2700;
pub const DEVICE_INFO_WORDS: u32 = 64;
/// `NV_PFIFO_ENGINE_STATUS(i)`.
pub const ENGINE_STATUS: u32 = 0x2640;
pub const ENGINE_STATUS_STRIDE: u32 = 8;
/// `NV_PFIFO_ENGINE_STATUS_ENGINE_BUSY` (bit 31).
pub const ENGINE_BUSY: u32 = 1 << 31;
/// `NV_PFIFO_ENGINE_STATUS_CTXSW_IN_PROGRESS` (bit 15).
pub const ENGINE_CTXSW: u32 = 1 << 15;
/// Read first, as nouveau does, so that `ENGINE_STATUS` is up to date.
pub const GR_ACTIVITY: u32 = 0x40_0700;
/// GR status: bit 0 busy.
pub const GR_STATUS: u32 = 0x40_060c;
pub const GR_BUSY: u32 = 1;
/// How often the park loop looks for work with `gp100_pmu_idle_s` set (ms); 1000 without.
pub const POLL_MS: u32 = 100;
/// `gp100_pmu_idle_s` at most (s).
pub const MAX_IDLE_S: u32 = 3600;

/// The `ENGINE_STATUS` indices of the engines in `NV_PTOP_DEVICE_INFO` (bit i: engine id i).
/// 0: none found (the signal is then never idle).
pub fn engine_mask(words: impl IntoIterator<Item = u32>) -> u16 {
    let mut mask = 0u16;
    for word in words {
        if word & 3 == 2 && word & 0x20 != 0 {
            mask |= 1 << ((word >> 26) & 0xf);
        }
    }
    mask
}

/// A word that is not a register value: a failed PRI access (0xbadf....) or all ones.
pub const fn not_a_value(word: u32) -> bool {
    word >> 16 == 0xbadf || word == u32::MAX
}

/// What one look found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Seen {
    /// No engine busy.
    Idle,
    /// GR status busy (or unreadable): the word.
    Graphics(u32),
    /// An engine busy, in a context switch, or unreadable: its id and its word.
    Engine(u32, u32),
}

impl Seen {
    pub const fn idle(self) -> bool {
        matches!(self, Self::Idle)
    }

    /// For notes: bit 31 GR, else the engine id in bits 7:0; then the word.
    pub const fn code(self) -> (u32, u32) {
        match self {
            Self::Idle => (0, 0),
            Self::Graphics(word) => (1 << 31, word),
            Self::Engine(id, word) => (id, word),
        }
    }
}

/// One look: the GR status word, then `status(id)` for every engine of `mask` (None: the read
/// failed). Any engine working, or anything unknown, is not idle; an empty mask is not idle.
pub fn look(gr_status: Option<u32>, mask: u16, mut status: impl FnMut(u32) -> Option<u32>) -> Seen {
    match gr_status {
        Some(word) if !not_a_value(word) && word & GR_BUSY == 0 => {}
        Some(word) => return Seen::Graphics(word),
        None => return Seen::Graphics(u32::MAX),
    }
    if mask == 0 {
        return Seen::Engine(0xff, 0);
    }
    for id in 0..16 {
        if mask & (1 << id) == 0 {
            continue;
        }
        match status(id) {
            Some(word) if !not_a_value(word) && word & (ENGINE_BUSY | ENGINE_CTXSW) == 0 => {}
            Some(word) => return Seen::Engine(id, word),
            None => return Seen::Engine(id, u32::MAX),
        }
    }
    Seen::Idle
}

/// What a look changed (`IdleWatch::sample`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    None,
    /// No work for the whole idle time: the target is rung 0 now. The ms without work.
    WentIdle(u64),
    /// Work while idle: the target is the limit's again. The ms the card was idle.
    Woke(u64),
}

/// The idle state from the looks: idle after `after_ms` of looks that all saw no work, awake
/// at the first look that sees work.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdleWatch {
    /// Since when no look saw work (ms; None: the last look saw work, or none yet).
    quiet_since: Option<u64>,
    /// Since when the target is rung 0 (None: not idle).
    idle_since: Option<u64>,
}

impl IdleWatch {
    pub const NEW: Self = Self {
        quiet_since: None,
        idle_since: None,
    };

    pub const fn idle(&self) -> bool {
        self.idle_since.is_some()
    }

    /// One look at `now_ms`; `after_ms` 0 never goes idle.
    pub fn sample(&mut self, now_ms: u64, idle: bool, after_ms: u64) -> Change {
        if !idle {
            self.quiet_since = None;
            return match self.idle_since.take() {
                Some(since) => Change::Woke(now_ms.saturating_sub(since)),
                None => Change::None,
            };
        }
        let quiet = *self.quiet_since.get_or_insert(now_ms);
        let quiet_ms = now_ms.saturating_sub(quiet);
        if after_ms == 0 || self.idle_since.is_some() || quiet_ms < after_ms {
            return Change::None;
        }
        self.idle_since = Some(now_ms);
        Change::WentIdle(quiet_ms)
    }
}

/// `WOKE`'s "what saw the work" when a compute client start woke the card
/// (`gp100_idle_wake_alloc`), not an engine (bit 31 is GR).
pub const WOKE_BY_START: u32 = 1 << 30;

/// An allocation class that starts a compute client on a GPU: `KEPLER_CHANNEL_GROUP_A` and
/// the GPFIFO channel classes up to Pascal's (`cl*06f.h` in NVIDIA's open-gpu-kernel-modules).
/// Every CUDA context creation allocates them; nvidia-smi allocates none.
pub const fn client_start_class(class: u32) -> bool {
    matches!(class, 0xa06c | 0xa06f | 0xa16f | 0xb06f | 0xc06f)
}

/// Compute client starts seen by the hold: the count the allocation path keeps per GPU
/// (wrapping), compared with the count at the last look.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StartWatch {
    /// The count at the last look (None: no look yet).
    last: Option<u32>,
}

impl StartWatch {
    pub const NEW: Self = Self { last: None };

    /// One look at `count`: true when it changed since the last look. The first look only
    /// takes the count (starts before the hold are not work for it).
    pub fn sample(&mut self, count: u32) -> bool {
        let started = self.last.is_some_and(|last| last != count);
        self.last = Some(count);
        started
    }
}

/// The limit the hold follows: the application clock limit, or, while idle, the lower of it
/// and `idle_khz` (rung 0's GPC clock).
pub fn target_limit(clock_limit: Option<u32>, idle: bool, idle_khz: u32) -> Option<u32> {
    match (clock_limit, idle) {
        (limit, false) => limit,
        (Some(limit), true) => Some(limit.min(idle_khz)),
        (None, true) => Some(idle_khz),
    }
}

/// `gp100_pmu_idle_s` as ms (0: off; above `MAX_IDLE_S`: off).
pub const fn after_ms(idle_s: u32) -> u64 {
    if idle_s > MAX_IDLE_S {
        0
    } else {
        idle_s as u64 * 1000
    }
}

#[cfg(test)]
#[path = "gp100_idle_tests.rs"]
mod tests;
