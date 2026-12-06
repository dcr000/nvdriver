//! GP100 (Tesla P100): how the runtime park loop takes the RM API node mutex, and what it
//! measured.
//!
//! The park loop (`adapter_start.rs` `park_legacy_runtime`) does the hold's periodic work under
//! the node mutex (`nv_rs_rmapi_lock`, one for every GPU and every RM API ioctl): the hold tick,
//! the PMGR power reading and the power cap governor, the utilisation sample, the facts. It
//! used to only try the mutex, and a client making ioctls back to back took it before the park
//! thread nearly every time (gaps of 9 to 31 s on the cards, report 54 D).
//!
//! A blocking lock there is safe only when no holder of the mutex can wait for the park thread.
//! The park thread serves three requests that an ioctl makes while it holds the mutex: the
//! clock request (event 4, only with a GP107 `RuntimeClockControl`), the GR reset (1) and the
//! HSHUB update (3). This loop answers 1 and 3 with -95 at once and serves 4 only when it has a
//! clock control. With `Mode::Block` the loop has no clock control (the clock request is then
//! refused by `nv_rs_runtime_request_clock` without waking it), and it tells the submitters of
//! 1 and 3 to answer themselves (`nv_rs_runtime_refuse_requests`), so no ioctl waits for it.
//! Linux mutexes hand the lock to a queued waiter that lost once (`MUTEX_FLAG_HANDOFF`), so a
//! queued park thread waits for at most the holders ahead of it.
//!
//! Short wakes (event 6, 100 ms apart with idle clocks or during a move's watch) still only try
//! the mutex, except for a limit move's watch samples, which block (`short_wake_blocks`).
//!
//! `Stats` measures both modes: locks taken, the longest wait for the mutex, the longest time it
//! was held, and the longest gap between two once-a-second ticks that got it.

/// The module parameter `gp100_park_lock`: this value blocks, anything else only tries.
pub const BLOCK: u32 = 1;

/// How the park loop takes the node mutex.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// `mutex_trylock` only (the old way; also with a clock control, which serves requests).
    Try,
    /// `mutex_lock` at every full wake.
    Block,
}

/// The mode for one runtime: blocking only with the parameter at `BLOCK`, a GP100 hold, and no
/// clock control (no clock request to serve).
pub const fn mode(parameter: u32, clock_control: bool, hold: bool) -> Mode {
    if parameter == BLOCK && hold && !clock_control {
        Mode::Block
    } else {
        Mode::Try
    }
}

/// A short wake (event 6) blocks only in `Mode::Block` and only for a limit move's watch.
pub const fn short_wake_blocks(mode: Mode, watching: bool) -> bool {
    matches!(mode, Mode::Block) && watching
}

/// A window of the statistics: noted at its end when it saw contention.
pub const WINDOW_NS: u64 = 60_000_000_000;
/// A wait for the mutex at least this long is contention.
pub const CONTENDED_WAIT_NS: u64 = 10_000_000;
/// A gap between two locked ticks at least this long is contention (a tick is due every 1 s).
pub const LATE_TICK_NS: u64 = 1_500_000_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Window {
    locks: u32,
    wait_ns: u64,
    hold_ns: u64,
    gap_ns: u64,
}

impl Window {
    fn values(&self) -> [u32; 4] {
        let ms = |ns: u64| u32::try_from(ns / 1_000_000).unwrap_or(u32::MAX);
        let us = |ns: u64| u32::try_from(ns / 1_000).unwrap_or(u32::MAX);
        [
            self.locks,
            ms(self.wait_ns),
            us(self.hold_ns),
            ms(self.gap_ns),
        ]
    }

    fn contended(&self) -> bool {
        self.wait_ns >= CONTENDED_WAIT_NS || self.gap_ns >= LATE_TICK_NS
    }
}

/// The park loop's lock statistics (monotonic ns).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stats {
    window_ns: u64,
    tick_ns: u64,
    window: Window,
    total: Window,
}

impl Stats {
    pub const fn new(now_ns: u64) -> Self {
        let empty = Window {
            locks: 0,
            wait_ns: 0,
            hold_ns: 0,
            gap_ns: 0,
        };
        Self {
            window_ns: now_ns,
            tick_ns: now_ns,
            window: empty,
            total: empty,
        }
    }

    /// The mutex was taken after `wait_ns` (0 for a try that got it).
    pub fn locked(&mut self, wait_ns: u64) {
        for w in [&mut self.window, &mut self.total] {
            w.locks = w.locks.saturating_add(1);
            w.wait_ns = w.wait_ns.max(wait_ns);
        }
    }

    /// The mutex was let go after `hold_ns`.
    pub fn unlocked(&mut self, hold_ns: u64) {
        for w in [&mut self.window, &mut self.total] {
            w.hold_ns = w.hold_ns.max(hold_ns);
        }
    }

    /// The once-a-second work ran under the mutex at `now_ns`; the gap is counted from the
    /// previous such tick (the first from `new`), in the window from no earlier than its start.
    pub fn tick(&mut self, now_ns: u64) {
        self.gaps(now_ns);
        self.tick_ns = now_ns;
    }

    fn gaps(&mut self, now_ns: u64) {
        let gap = now_ns.saturating_sub(self.tick_ns);
        let in_window = now_ns.saturating_sub(self.tick_ns.max(self.window_ns));
        self.total.gap_ns = self.total.gap_ns.max(gap);
        self.window.gap_ns = self.window.gap_ns.max(in_window);
    }

    /// At or after `WINDOW_NS` from the window's start a new window begins; the one that ended
    /// is returned when it saw contention: locks, longest wait (ms), longest hold (us), longest
    /// tick gap (ms). A gap still open (no tick since the last one) counts too, and the next
    /// window counts it from its own start.
    pub fn window_end(&mut self, now_ns: u64) -> Option<[u32; 4]> {
        if now_ns.saturating_sub(self.window_ns) < WINDOW_NS {
            return None;
        }
        self.gaps(now_ns);
        let ended = self.window;
        self.window = Window::default();
        self.window_ns = now_ns;
        ended.contended().then(|| ended.values())
    }

    /// The whole run's values at `now_ns`, as `window_end` (an open gap counts).
    pub fn totals(&mut self, now_ns: u64) -> [u32; 4] {
        self.gaps(now_ns);
        self.total.values()
    }
}

#[cfg(test)]
#[path = "gp100_park_lock_tests.rs"]
mod tests;
