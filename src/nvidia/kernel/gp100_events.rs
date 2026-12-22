//! Tesla P100 (GP100) engine interrupts for the Pascal runtime, on an MSI vector of the GPU's own.
//!
//! The Pascal runtime takes no interrupts: stall interrupts are serviced only when libcuda calls
//! `MC_SERVICE_INTERRUPTS` (`0x20801702`), and the engines' non-stall interrupts never become the
//! RM events libcuda waits on, so every blocking wait ran to libcuda's poll timeout (8 x 1 s at
//! context creation on the P100). This module, between `activate_legacy_runtime` and the
//! runtime's deactivation (`adapter_start.rs` `serve_gp107_runtime`, GP100 only):
//! - takes one MSI vector (`nv_rs_irq_prepare`, as the GA10x event code does);
//! - enables the PMC non-stall bits of GR and LCE0..2 (`0x164`) and, with `gp100_events` bit 1,
//!   the PMC stall bits of GR and PFIFO (`0x160`);
//! - in hard IRQ clears the non-stall sources and masks the stall bits (`gp100_nonstall::top`),
//!   then re-arms the MSI (`0x88704 = 0`);
//! - in the IRQ thread services the stall bank (PGRAPH and PFIFO/PBDMA) with the same code `MC_SERVICE_INTERRUPTS`
//!   runs (`rmapi_node::service_gpu_interrupts`, RM API node lock only tried), enables the stall
//!   bit again, and posts the non-stall slots as RM events (`nv_rs_rmapi_engine_events` ->
//!   `gsp_route.rs` `nv_rs_gpu_events`, the GV100 / GA10x path: every OS-event file registered
//!   with `NV01_EVENT_NONSTALL_INTR` for GR0 `0x0c` or CE0..2 `0x17..0x19` on the GPU's subdevice
//!   is posted, and its poll returns readable).
//!
//! The stall bit is enabled again only when it is not pending (`gp100_nonstall::service_and_rearm`:
//! a trap that arrives between the service and the enable is serviced too). One that is still
//! left masked (busy lock, round limit) is enabled again by the next `MC_SERVICE_INTERRUPTS`
//! ([`kick_parked`]). Before that, one such race turned the stall service off until unload and
//! every later CUDA start on the GPU waited 8 x 1 s (report 34).
//!
//! At stop every enable this module set is cleared again and the vector is freed before the
//! runtime is deactivated and the ACR restore runs. A storm guard turns everything off for the
//! session (one error line) above `STORM_LIMIT` interrupts per `STORM_WINDOW_NS`.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};

use crate::ga10x_gsp;
use crate::irq::{IrqCallbacks, HANDLED, MSI, NONE, WAKE_THREAD};
use nv_rs_core::gpu::gp100_nonstall::{self as ns, flags, mode, note, Bar0, Routing};
use nv_rs_core::rmapi::providers::kernel_ce::GP100_PCIE_PRESENT;

unsafe extern "C" {
    fn nv_rs_irq_prepare(
        pci: *mut c_void,
        allowed: u32,
        max_vectors: u32,
        ops: *const IrqCallbacks,
        ctx: *mut c_void,
        out: *mut *mut c_void,
    ) -> i32;
    fn nv_rs_irq_arm(irq: *mut c_void) -> i32;
    fn nv_rs_irq_close(irq: *mut c_void) -> i32;
    fn nv_rs_pci_read32_irq(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_write32_irq(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_pci_gpu_id(pci: *mut c_void) -> u32;
    fn nv_rs_rmapi_engine_events(gpu: u32, mask: u32) -> i32;
    fn nv_rs_rmapi_engine_events_later();
    fn nv_rs_rmapi_node_trylock() -> i32;
    fn nv_rs_rmapi_node_unlock();
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_gp100_events() -> u32;
}

const ENODEV: i32 = -19;
/// Tries of the RM API node lock from the IRQ thread, about 75 us apart (about 150-200 ms).
const LOCK_TRIES: u32 = 2000;
const MAX_GP100: usize = 4;
/// `note::PARK` and `note::KICK` lines taken this module load (`ns::EVERY_NOTE_CAP` each, all
/// GPUs together; not reset per activation).
static PARK_NOTES: AtomicU32 = AtomicU32::new(0);
static KICK_NOTES: AtomicU32 = AtomicU32::new(0);

struct Io(*mut c_void);

impl Bar0 for Io {
    fn rd(&mut self, offset: u32) -> u32 {
        let mut v = u32::MAX;
        unsafe { nv_rs_pci_read32_irq(self.0, u64::from(offset), &mut v) };
        v
    }
    fn wr(&mut self, offset: u32, value: u32) {
        unsafe { nv_rs_pci_write32_irq(self.0, u64::from(offset), value) };
    }
}

/// [`Routing`] of one entry: written in [`start`] before the vector exists and in [`reset`],
/// read by the top half.
struct RoutingCell {
    gr_bit: AtomicU32,
    ce_bit: [AtomicU32; ns::MAX_LCE],
}

impl RoutingCell {
    #[allow(clippy::declare_interior_mutable_const)]
    const NONE: Self = Self {
        gr_bit: AtomicU32::new(u32::MAX),
        ce_bit: [const { AtomicU32::new(u32::MAX) }; ns::MAX_LCE],
    };

    fn store(&self, routing: &Routing) {
        self.gr_bit.store(routing.gr_bit, Ordering::Release);
        for (cell, bit) in self.ce_bit.iter().zip(routing.ce_bit) {
            cell.store(bit, Ordering::Release);
        }
    }

    fn load(&self) -> Routing {
        let mut routing = Routing::NONE;
        routing.gr_bit = self.gr_bit.load(Ordering::Acquire);
        for (bit, cell) in routing.ce_bit.iter_mut().zip(&self.ce_bit) {
            *bit = cell.load(Ordering::Acquire);
        }
        routing
    }
}

/// One P100's interrupts. `routing` and the `owned_*` masks are written only in [`start`]
/// before the vector exists and in [`release`] after it is gone. Only shared references to an
/// entry are ever made: the handlers, [`kick_parked`] and [`retry`] look at it while [`start`]
/// and [`stop`] run.
struct Entry {
    pci: AtomicPtr<c_void>,
    irq: AtomicPtr<c_void>,
    gpu: AtomicU32,
    routing: RoutingCell,
    /// Every enable bit this entry may set, cleared again at mask and at stop.
    owned_nonstall: AtomicU32,
    owned_stall: AtomicU32,
    /// Non-stall bits enabled now (stuck bits leave it).
    nonstall: AtomicU32,
    on: AtomicBool,
    pending: AtomicU32,
    stall_pending: AtomicBool,
    stall_parked: AtomicBool,
    /// The stall service hit its own rate limit: off for the session.
    stall_off: AtomicBool,
    stall_win_start: AtomicU64,
    stall_win_count: AtomicU32,
    tripped: AtomicBool,
    trip_logged: AtomicBool,
    first_logged: AtomicBool,
    win_start: AtomicU64,
    win_count: AtomicU32,
    stuck: AtomicU32,
    foreign: AtomicU32,
    flags: AtomicU32,
    seen: AtomicU32,
    registered: AtomicU32,
    irqs: AtomicU64,
    posts: AtomicU64,
    stall_serviced: AtomicU64,
    /// A stall interrupt pending again right after a service or the enable, serviced again.
    stall_races: AtomicU64,
    /// The stall bit left masked (round limit or busy lock).
    stall_parks: AtomicU64,
    /// `now_ns` when the stall bit went from enabled to parked, for `note::KICK`.
    park_since_ns: AtomicU64,
    /// `MC_SERVICE_INTERRUPTS` enabled a masked stall bit again.
    stall_kicks: AtomicU64,
    race_logged: AtomicBool,
    park_noted: AtomicBool,
    kick_logged: AtomicBool,
}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY: Entry = Entry {
    pci: AtomicPtr::new(core::ptr::null_mut()),
    irq: AtomicPtr::new(core::ptr::null_mut()),
    gpu: AtomicU32::new(0),
    routing: RoutingCell::NONE,
    owned_nonstall: AtomicU32::new(0),
    owned_stall: AtomicU32::new(0),
    nonstall: AtomicU32::new(0),
    on: AtomicBool::new(false),
    pending: AtomicU32::new(0),
    stall_pending: AtomicBool::new(false),
    stall_parked: AtomicBool::new(false),
    stall_off: AtomicBool::new(false),
    stall_win_start: AtomicU64::new(0),
    stall_win_count: AtomicU32::new(0),
    tripped: AtomicBool::new(false),
    trip_logged: AtomicBool::new(false),
    first_logged: AtomicBool::new(false),
    win_start: AtomicU64::new(0),
    win_count: AtomicU32::new(0),
    stuck: AtomicU32::new(0),
    foreign: AtomicU32::new(0),
    flags: AtomicU32::new(0),
    seen: AtomicU32::new(0),
    registered: AtomicU32::new(0),
    irqs: AtomicU64::new(0),
    posts: AtomicU64::new(0),
    stall_serviced: AtomicU64::new(0),
    stall_races: AtomicU64::new(0),
    stall_parks: AtomicU64::new(0),
    park_since_ns: AtomicU64::new(0),
    stall_kicks: AtomicU64::new(0),
    race_logged: AtomicBool::new(false),
    park_noted: AtomicBool::new(false),
    kick_logged: AtomicBool::new(false),
};
static GP100: [Entry; MAX_GP100] = [EMPTY; MAX_GP100];

fn sat(v: u64) -> u32 {
    u32::try_from(v).unwrap_or(u32::MAX)
}

impl Entry {
    fn pci(&self) -> *mut c_void {
        self.pci.load(Ordering::Acquire)
    }

    fn owned_nonstall(&self) -> u32 {
        self.owned_nonstall.load(Ordering::Acquire)
    }

    fn owned_stall(&self) -> u32 {
        self.owned_stall.load(Ordering::Acquire)
    }

    fn clear_owned(&self, io: &mut Io) {
        let (nonstall, stall) = (self.owned_nonstall(), self.owned_stall());
        if nonstall != 0 {
            io.wr(ns::PMC_INTR_EN_CLEAR_NONSTALL, nonstall);
        }
        if stall != 0 {
            io.wr(ns::PMC_INTR_EN_CLEAR_STALL, stall);
        }
    }

    /// Thread: a stall-bank interrupt (PGRAPH or PFIFO) fired and is masked. The RM API node lock is only tried. With
    /// it held, [`Entry::service_and_rearm_locked`] runs the service `MC_SERVICE_INTERRUPTS` runs
    /// and enables the bit again, servicing again a trap that arrived meanwhile. A bit that stays
    /// masked (busy lock, round limit) is parked; libcuda's `MC_SERVICE_INTERRUPTS` services it
    /// and [`kick_parked`] enables it again there.
    fn service_stall(&self) {
        let gpu = self.gpu.load(Ordering::Acquire);
        if self.stall_off.load(Ordering::Acquire) {
            return;
        }
        let (start, count, trip) = ns::stall_tick(
            self.stall_win_start.load(Ordering::Relaxed),
            self.stall_win_count.load(Ordering::Relaxed),
            ga10x_gsp::now_ns(),
        );
        self.stall_win_start.store(start, Ordering::Relaxed);
        self.stall_win_count.store(count, Ordering::Relaxed);
        if trip {
            // the bit is masked (top half) and stays masked; MC_SERVICE_INTERRUPTS still works
            self.stall_off.store(true, Ordering::Release);
            self.stall_parked.store(true, Ordering::Release);
            self.flags.fetch_or(flags::STALL_STORM, Ordering::Relaxed);
            Io(self.pci()).wr(ns::PMC_INTR_EN_CLEAR_STALL, self.owned_stall());
            ga10x_gsp::error(
                self.pci(),
                b"gp100 events: GR stall service rate limit, off (GPU, limit, window ns, 0)\0",
                u64::from(gpu),
                u64::from(ns::STALL_LIMIT),
                ns::STORM_WINDOW_NS,
                0,
            );
            return;
        }
        let mut tries = 0u32;
        loop {
            if !self.on.load(Ordering::Acquire) {
                return;
            }
            if unsafe { nv_rs_rmapi_node_trylock() } != 0 {
                unsafe {
                    self.service_and_rearm_locked(gpu);
                    nv_rs_rmapi_node_unlock();
                }
                return;
            }
            tries += 1;
            if tries > LOCK_TRIES {
                self.park(true);
                return;
            }
            ga10x_gsp::sleep_us(75);
        }
    }

    /// The stall bit stays masked and pending: counted, flagged, the first one noted, and each
    /// one noted up to `ns::EVERY_NOTE_CAP` (diagnostic). A park of a bit that was not parked
    /// yet takes the time for `note::KICK`.
    fn park(&self, lock_busy: bool) {
        if !self.stall_parked.swap(true, Ordering::AcqRel) {
            self.park_since_ns.store(ga10x_gsp::now_ns(), Ordering::Relaxed);
        }
        self.stall_parks.fetch_add(1, Ordering::Relaxed);
        self.flags.fetch_or(
            if lock_busy {
                flags::STALL_LOCK_BUSY
            } else {
                flags::STALL_PARKED
            },
            Ordering::Relaxed,
        );
        if !self.park_noted.swap(true, Ordering::AcqRel) {
            unsafe {
                nv_rs_bringup_note(
                    self.pci(),
                    note::FIRST_PARK,
                    ns::pack_first_park(self.stall_serviced.load(Ordering::Relaxed), lock_busy),
                )
            };
        }
        if PARK_NOTES
            .fetch_update(Ordering::Relaxed, Ordering::Relaxed, ns::note_take)
            .is_ok()
        {
            unsafe {
                nv_rs_bringup_note(
                    self.pci(),
                    note::PARK,
                    ns::pack_first_park(self.stall_serviced.load(Ordering::Relaxed), lock_busy),
                )
            };
        }
    }

    /// Services GR's stall interrupt and enables our stall bit again (`ns::service_and_rearm`).
    /// Returns whether the bit is enabled. With the storm guard tripped, the stall service off or
    /// the entry stopping, it only services and leaves the bit as it is.
    ///
    /// # Safety
    /// Caller holds the RM API node lock (`nv_rs_rmapi_lock`).
    unsafe fn service_and_rearm_locked(&self, gpu: u32) -> bool {
        let blocked = || {
            !self.on.load(Ordering::Acquire)
                || self.tripped.load(Ordering::Acquire)
                || self.stall_off.load(Ordering::Acquire)
        };
        let owned_stall = self.owned_stall();
        if owned_stall == 0 || blocked() {
            unsafe { crate::rmapi_node::service_gpu_interrupts(gpu) };
            self.stall_serviced.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let mut io = Io(self.pci());
        let r = ns::service_and_rearm(
            &mut io,
            owned_stall,
            ns::STALL_REARM_ROUNDS,
            |_| unsafe { crate::rmapi_node::service_gpu_interrupts(gpu) },
        );
        self.stall_serviced.fetch_add(u64::from(r.services), Ordering::Relaxed);
        if r.races != 0 {
            self.stall_races.fetch_add(u64::from(r.races), Ordering::Relaxed);
            if !self.race_logged.swap(true, Ordering::AcqRel) {
                ga10x_gsp::note(
                    self.pci(),
                    b"gp100 events: stall raced re-enable (GPU, races, services, interrupts)\0",
                    u64::from(gpu),
                    u64::from(r.races),
                    self.stall_serviced.load(Ordering::Relaxed),
                    self.irqs.load(Ordering::Relaxed),
                );
            }
        }
        if blocked() {
            // the storm guard or the stop ran meanwhile: their masking wins
            self.clear_owned(&mut io);
            return false;
        }
        if r.enabled {
            self.stall_parked.store(false, Ordering::Release);
        } else {
            self.park(false);
        }
        r.enabled
    }

    /// Thread: posts the pending slots; the node lock is only tried (as `ga10x_events.rs` `post`),
    /// and what stays pending goes to the deferred retry ([`retry`]).
    fn post(&self) {
        let gpu = self.gpu.load(Ordering::Acquire);
        let mut tries = 0u32;
        loop {
            let p = self.pending.swap(0, Ordering::AcqRel);
            if p == 0 {
                return;
            }
            let n = unsafe { nv_rs_rmapi_engine_events(gpu, p) };
            if n >= 0 {
                self.posts.fetch_add(1, Ordering::Relaxed);
                self.registered.fetch_max(n as u32, Ordering::Relaxed);
                if !self.first_logged.swap(true, Ordering::AcqRel) {
                    ga10x_gsp::note(
                        self.pci(),
                        b"gp100 events: first post (GPU, slots, registered, interrupts)\0",
                        u64::from(gpu),
                        u64::from(p),
                        n as u64,
                        self.irqs.load(Ordering::Relaxed),
                    );
                }
                continue;
            }
            self.pending.fetch_or(p, Ordering::AcqRel);
            tries += 1;
            if !self.on.load(Ordering::Acquire) {
                return;
            }
            if tries > LOCK_TRIES {
                self.flags.fetch_or(flags::POST_DEFERRED, Ordering::Relaxed);
                unsafe { nv_rs_rmapi_engine_events_later() };
                return;
            }
            ga10x_gsp::sleep_us(75);
        }
    }
}

unsafe extern "C" fn gp100_mask(ctx: *mut c_void) -> i32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        e.on.store(false, Ordering::Release);
        e.clear_owned(&mut Io(e.pci()));
        0
    }
}

unsafe extern "C" fn gp100_unmask(ctx: *mut c_void) -> i32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        let m = e.nonstall.load(Ordering::Acquire);
        let owned_stall = e.owned_stall();
        if e.tripped.load(Ordering::Acquire) || m | owned_stall == 0 {
            return ENODEV;
        }
        e.on.store(true, Ordering::Release);
        let mut io = Io(e.pci());
        io.wr(ns::MSI_REARM, 0);
        if m != 0 {
            io.wr(ns::PMC_INTR_EN_SET_NONSTALL, m);
        }
        if owned_stall != 0
            && !e.stall_parked.load(Ordering::Acquire)
            && !e.stall_off.load(Ordering::Acquire)
        {
            io.wr(ns::PMC_INTR_EN_SET_STALL, owned_stall);
        }
        0
    }
}

unsafe extern "C" fn gp100_top(ctx: *mut c_void, _vector: u32) -> u32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        let pci = e.pci();
        if pci.is_null() {
            return NONE;
        }
        let mut io = Io(pci);
        e.irqs.fetch_add(1, Ordering::Relaxed);
        let (start, count, trip) = ns::storm_tick(
            e.win_start.load(Ordering::Relaxed),
            e.win_count.load(Ordering::Relaxed),
            ga10x_gsp::now_ns(),
        );
        e.win_start.store(start, Ordering::Relaxed);
        e.win_count.store(count, Ordering::Relaxed);
        if trip && !e.tripped.swap(true, Ordering::AcqRel) {
            e.clear_owned(&mut io);
            e.nonstall.store(0, Ordering::Release);
            e.flags.fetch_or(flags::TRIPPED, Ordering::Relaxed);
        }
        let (nonstall, stall) = if e.tripped.load(Ordering::Acquire) {
            (0, 0) // only foreign stall bits are still masked
        } else if e.stall_off.load(Ordering::Acquire) {
            (e.nonstall.load(Ordering::Acquire), 0)
        } else {
            (e.nonstall.load(Ordering::Acquire), e.owned_stall())
        };
        let t = ns::top(&mut io, &e.routing.load(), nonstall, stall);
        if t.stuck != 0 {
            e.nonstall.fetch_and(!t.stuck, Ordering::AcqRel);
            e.stuck.fetch_or(t.stuck, Ordering::Relaxed);
        }
        if t.foreign != 0 {
            e.foreign.fetch_or(t.foreign, Ordering::Relaxed);
        }
        if t.slots != 0 {
            e.pending.fetch_or(t.slots, Ordering::AcqRel);
            e.seen.fetch_or(t.slots, Ordering::Relaxed);
        }
        if t.stall {
            e.stall_pending.store(true, Ordering::Release);
        }
        io.wr(ns::MSI_REARM, 0);
        let log_trip = e.tripped.load(Ordering::Acquire) && !e.trip_logged.load(Ordering::Acquire);
        if t.slots != 0 || t.stall || log_trip {
            WAKE_THREAD
        } else if t.claimed {
            HANDLED
        } else {
            NONE
        }
    }
}

unsafe extern "C" fn gp100_thread(ctx: *mut c_void, _vector: u32) {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        if e.tripped.load(Ordering::Acquire) {
            if !e.trip_logged.swap(true, Ordering::AcqRel) {
                ga10x_gsp::error(
                    e.pci(),
                    b"gp100 events: storm guard tripped, all off (GPU, interrupts, limit, window ns)\0",
                    u64::from(e.gpu.load(Ordering::Relaxed)),
                    e.irqs.load(Ordering::Relaxed),
                    u64::from(ns::STORM_LIMIT),
                    ns::STORM_WINDOW_NS,
                );
            }
            return;
        }
        // a parked bit is retried on any thread run
        if e.stall_pending.swap(false, Ordering::AcqRel)
            | e.stall_parked.load(Ordering::Acquire)
        {
            e.service_stall();
        }
        if e.on.load(Ordering::Acquire) {
            e.post();
        }
    }
}

static GP100_OPS: IrqCallbacks = IrqCallbacks {
    mask: gp100_mask,
    unmask: gp100_unmask,
    top: gp100_top,
    thread: gp100_thread,
};

fn find(pci: *mut c_void) -> Option<&'static Entry> {
    GP100.iter().find(|e| e.pci() == pci)
}

fn claim(pci: *mut c_void) -> Option<&'static Entry> {
    GP100.iter().find(|e| {
        e.pci
            .compare_exchange(
                core::ptr::null_mut(),
                pci,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
    })
}

fn reset(e: &Entry) {
    e.irq.store(core::ptr::null_mut(), Ordering::Relaxed);
    e.gpu.store(0, Ordering::Relaxed);
    e.routing.store(&Routing::NONE);
    e.owned_nonstall.store(0, Ordering::Relaxed);
    e.owned_stall.store(0, Ordering::Relaxed);
    e.nonstall.store(0, Ordering::Relaxed);
    e.on.store(false, Ordering::Relaxed);
    e.pending.store(0, Ordering::Relaxed);
    e.stall_pending.store(false, Ordering::Relaxed);
    e.stall_parked.store(false, Ordering::Relaxed);
    e.stall_off.store(false, Ordering::Relaxed);
    e.stall_win_start.store(0, Ordering::Relaxed);
    e.stall_win_count.store(0, Ordering::Relaxed);
    e.tripped.store(false, Ordering::Relaxed);
    e.trip_logged.store(false, Ordering::Relaxed);
    e.first_logged.store(false, Ordering::Relaxed);
    e.win_start.store(0, Ordering::Relaxed);
    e.win_count.store(0, Ordering::Relaxed);
    e.stuck.store(0, Ordering::Relaxed);
    e.foreign.store(0, Ordering::Relaxed);
    e.flags.store(0, Ordering::Relaxed);
    e.seen.store(0, Ordering::Relaxed);
    e.registered.store(0, Ordering::Relaxed);
    e.irqs.store(0, Ordering::Relaxed);
    e.posts.store(0, Ordering::Relaxed);
    e.stall_serviced.store(0, Ordering::Relaxed);
    e.stall_races.store(0, Ordering::Relaxed);
    e.stall_parks.store(0, Ordering::Relaxed);
    e.park_since_ns.store(0, Ordering::Relaxed);
    e.stall_kicks.store(0, Ordering::Relaxed);
    e.race_logged.store(false, Ordering::Relaxed);
    e.park_noted.store(false, Ordering::Relaxed);
    e.kick_logged.store(false, Ordering::Relaxed);
}

/// Gives the entry back once its vector is closed. [`retry`] and [`kick_parked`] run under the
/// RM API node lock and may be past their `on` check: they finish with the entry as it was
/// (`retry` would post for GPU 0; `kick_parked` would leave the stall bit enabled with nothing
/// left to clear it). The caller holds the RM API lock, which is taken before the node lock.
fn release(e: &Entry) {
    let _node = unsafe { crate::rmapi_node::RmapiNodeLockGuard::acquire() };
    reset(e);
    e.pci.store(core::ptr::null_mut(), Ordering::Release);
}

fn errno_note(rc: i32) -> u32 {
    0x8000_0000 | rc.unsigned_abs()
}

/// After the GP100 runtime's live engine is active: the vector, the handlers and the enables.
/// Any failure leaves the runtime exactly as before (no interrupts, libcuda's poll fallback).
#[inline(never)]
pub(crate) fn start(pci: *mut c_void) {
    if pci.is_null() {
        return;
    }
    let want = unsafe { nv_rs_gp100_events() };
    if want & (mode::NONSTALL | mode::GR_STALL) == 0 {
        unsafe { nv_rs_bringup_note(pci, note::START, 1) };
        return;
    }
    let gpu = unsafe { nv_rs_pci_gpu_id(pci) };
    if gpu == u32::MAX {
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(ENODEV)) };
        return;
    }
    if find(pci).is_some() {
        return; // already on
    }
    let Some(e) = claim(pci) else {
        unsafe { nv_rs_bringup_note(pci, note::START, 3) };
        return;
    };
    reset(e);
    e.gpu.store(gpu, Ordering::Release);
    let mut io = Io(pci);
    let routing =
        Routing::from_ptop(|i| io.rd(ns::PTOP_DEVICE_INFO + 4 * i), GP100_PCIE_PRESENT);
    e.routing.store(&routing);
    let owned_nonstall = if want & mode::NONSTALL != 0 {
        routing.nonstall_mask()
    } else {
        0
    };
    let owned_stall = if want & mode::GR_STALL != 0 {
        routing.stall_mask()
    } else {
        0
    };
    e.owned_nonstall.store(owned_nonstall, Ordering::Release);
    e.owned_stall.store(owned_stall, Ordering::Release);
    e.nonstall.store(owned_nonstall, Ordering::Release);
    let ce = [0u32, 1, 2].map(|i| io.rd(ns::CE_INTR_ENABLE + ns::CE_STRIDE * i));
    let en0 = io.rd(ns::PMC_INTR_EN_STALL);
    unsafe {
        nv_rs_bringup_note(pci, note::NONSTALL_MASK, owned_nonstall);
        nv_rs_bringup_note(pci, note::STALL_MASK, owned_stall);
        nv_rs_bringup_note(pci, note::EN_STALL_BEFORE, en0);
        nv_rs_bringup_note(pci, note::EN_NONSTALL_BEFORE, io.rd(ns::PMC_INTR_EN_NONSTALL));
        nv_rs_bringup_note(
            pci,
            note::SOURCE_ENABLES,
            ns::pack_source_enables(io.rd(ns::GR_NONSTALL_ENABLE), ce),
        );
    }
    if owned_nonstall | owned_stall == 0 {
        unsafe { nv_rs_bringup_note(pci, note::START, 2) };
        release(e);
        return;
    }
    let mut irq = core::ptr::null_mut();
    let ctx = core::ptr::from_ref(e).cast_mut().cast::<c_void>();
    let rc = unsafe { nv_rs_irq_prepare(pci, MSI, 1, &GP100_OPS, ctx, &mut irq) };
    if rc != 0 || irq.is_null() {
        let rc = if rc != 0 { rc } else { ENODEV };
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(rc)) };
        release(e);
        return;
    }
    e.irq.store(irq, Ordering::Release);
    let rc = unsafe { nv_rs_irq_arm(irq) };
    if rc != 0 {
        e.irq.store(core::ptr::null_mut(), Ordering::Release);
        let closed = unsafe { nv_rs_irq_close(irq) };
        e.clear_owned(&mut io);
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(rc)) };
        if closed == 0 {
            release(e);
        }
        return;
    }
    unsafe { nv_rs_bringup_note(pci, note::START, 0) };
    ga10x_gsp::note(
        pci,
        b"gp100 events: on (GPU, non-stall mask, stall mask, PMC_INTR_EN(0) before)\0",
        u64::from(gpu),
        u64::from(owned_nonstall),
        u64::from(owned_stall),
        u64::from(en0),
    );
}

/// Before the GP100 runtime is deactivated: everything [`start`] enabled off, the vector freed,
/// the counters noted. Nothing happens for a GPU [`start`] did not arm.
#[inline(never)]
pub(crate) fn stop(pci: *mut c_void) {
    if pci.is_null() {
        return;
    }
    let Some(e) = find(pci) else {
        return;
    };
    e.on.store(false, Ordering::Release);
    let irq = e.irq.swap(core::ptr::null_mut(), Ordering::AcqRel);
    let closed = if irq.is_null() {
        0
    } else {
        unsafe { nv_rs_irq_close(irq) }
    };
    let mut io = Io(pci);
    e.clear_owned(&mut io);
    let mut fl = e.flags.load(Ordering::Relaxed);
    if e.stall_parked.load(Ordering::Relaxed) {
        fl |= flags::STALL_PARKED;
    }
    unsafe {
        nv_rs_bringup_note(pci, note::IRQS, sat(e.irqs.load(Ordering::Relaxed)));
        nv_rs_bringup_note(pci, note::POSTS, sat(e.posts.load(Ordering::Relaxed)));
        nv_rs_bringup_note(
            pci,
            note::SEEN,
            ns::pack_seen(e.seen.load(Ordering::Relaxed), e.registered.load(Ordering::Relaxed)),
        );
        nv_rs_bringup_note(
            pci,
            note::STALL_SERVICED,
            sat(e.stall_serviced.load(Ordering::Relaxed)),
        );
        nv_rs_bringup_note(pci, note::FLAGS, fl);
        nv_rs_bringup_note(pci, note::STALL_RACES, sat(e.stall_races.load(Ordering::Relaxed)));
        nv_rs_bringup_note(pci, note::STALL_PARKS, sat(e.stall_parks.load(Ordering::Relaxed)));
        nv_rs_bringup_note(pci, note::STALL_KICKS, sat(e.stall_kicks.load(Ordering::Relaxed)));
        nv_rs_bringup_note(pci, note::STUCK, e.stuck.load(Ordering::Relaxed));
        nv_rs_bringup_note(pci, note::FOREIGN, e.foreign.load(Ordering::Relaxed));
        nv_rs_bringup_note(pci, note::EN_NONSTALL_AFTER, io.rd(ns::PMC_INTR_EN_NONSTALL));
        nv_rs_bringup_note(pci, note::EN_STALL_AFTER, io.rd(ns::PMC_INTR_EN_STALL));
    }
    ga10x_gsp::note(
        pci,
        b"gp100 events: off (close rc, interrupts, posts, GR stall services)\0",
        closed as u64,
        e.irqs.load(Ordering::Relaxed),
        e.posts.load(Ordering::Relaxed),
        e.stall_serviced.load(Ordering::Relaxed),
    );
    if closed == 0 {
        release(e);
    }
    // a failed close keeps the entry claimed: the handlers may still point at it
}

/// `MC_SERVICE_INTERRUPTS` (`rmapi_node.rs`), right after its service, with the RM API node lock
/// held: a GP100 stall bit that was left masked (busy lock, round limit) is serviced and enabled
/// again. Without this, a parked bit stayed masked until the module was unloaded, and every later
/// software-method trap on that GPU waited for libcuda's 1 s timeout (report 34).
///
/// # Safety
/// Caller holds the RM API node lock (`nv_rs_rmapi_lock`).
pub(crate) unsafe fn kick_parked() {
    for e in &GP100 {
        if e.pci().is_null()
            || !e.on.load(Ordering::Acquire)
            || e.owned_stall() == 0
            || !e.stall_parked.load(Ordering::Acquire)
            || e.tripped.load(Ordering::Acquire)
            || e.stall_off.load(Ordering::Acquire)
        {
            continue;
        }
        let gpu = e.gpu.load(Ordering::Acquire);
        if unsafe { e.service_and_rearm_locked(gpu) } {
            e.stall_kicks.fetch_add(1, Ordering::Relaxed);
            if KICK_NOTES
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, ns::note_take)
                .is_ok()
            {
                let ms = ns::parked_ms(
                    e.park_since_ns.load(Ordering::Relaxed),
                    ga10x_gsp::now_ns(),
                );
                unsafe { nv_rs_bringup_note(e.pci(), note::KICK, ms) };
            }
            if !e.kick_logged.swap(true, Ordering::AcqRel) {
                ga10x_gsp::note(
                    e.pci(),
                    b"gp100 events: stall bit re-enabled by MC_SERVICE (GPU, parks, services, irqs)\0",
                    u64::from(gpu),
                    e.stall_parks.load(Ordering::Relaxed),
                    e.stall_serviced.load(Ordering::Relaxed),
                    e.irqs.load(Ordering::Relaxed),
                );
            }
        }
    }
}

/// The deferred retry (`ga10x_events::retry`, under the RM API node's lock): slots the IRQ thread
/// could not post are posted now.
pub(crate) fn retry(post_now: &mut dyn FnMut(u32, u32)) {
    for e in &GP100 {
        if e.pci().is_null() || !e.on.load(Ordering::Acquire) {
            continue;
        }
        let gpu = e.gpu.load(Ordering::Acquire);
        let p = e.pending.swap(0, Ordering::AcqRel);
        if p != 0 {
            post_now(gpu, p);
            e.posts.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    std::thread_local! {
        static POSTED: Cell<Option<(u32, u32)>> = const { Cell::new(None) };
        static STALL_MASK: Cell<u32> = const { Cell::new(0) };
    }

    const PCI: *mut c_void = core::ptr::without_provenance_mut(0x1000);

    /// A retry that is past its `on` check while the entry is given back still posts for the
    /// entry's GPU, and a kick still sees the stall bit it has to clear.
    #[test]
    fn release_waits_for_what_runs_under_the_node_lock() {
        let e = claim(PCI).expect("a free entry");
        reset(e);
        e.gpu.store(7, Ordering::Release);
        e.owned_stall.store(0x1100, Ordering::Release);
        e.pending.store(0x5, Ordering::Release);
        e.on.store(true, Ordering::Release);
        crate::rmapi_node::test_after_next_node_lock(|| {
            STALL_MASK.set(find(PCI).map_or(0, Entry::owned_stall));
            retry(&mut |gpu, slots| POSTED.set(Some((gpu, slots))));
        });
        release(e);
        assert_eq!(POSTED.get(), Some((7, 0x5)));
        assert_eq!(STALL_MASK.get(), 0x1100);

        assert!(find(PCI).is_none());
        assert_eq!((e.owned_stall(), e.gpu.load(Ordering::Relaxed)), (0, 0));
        POSTED.set(None);
        retry(&mut |gpu, slots| POSTED.set(Some((gpu, slots))));
        assert_eq!(POSTED.get(), None);
    }

    #[test]
    fn routing_cell_keeps_what_ptop_gave() {
        let cell = RoutingCell::NONE;
        assert_eq!(cell.load(), Routing::NONE);
        let mut routing = Routing::NONE;
        routing.gr_bit = 12;
        for (i, bit) in routing.ce_bit.iter_mut().enumerate() {
            *bit = 5 + i as u32;
        }
        cell.store(&routing);
        assert_eq!(cell.load(), routing);
    }
}
