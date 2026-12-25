//! GP100 PMU RTOS voltage guard: an always-on watch of both P100 regulators (the PWM one and
//! the GPIO-VID one, `gp100_guard::Window`) from the moment the RTOS CPU starts until teardown
//! resets the PMU. Child module of `gm200`, used by `gm200::rtos` (gp100_pmu.rs).
//!
//! A relative hrtimer (`nano_timer`, Linux hrtimer in hard interrupt context) fires about every
//! millisecond and re-arms itself. Each pass reads the watched registers through the lock-free
//! interrupt accessors (`nv_rs_pci_read32_irq`: no mutex, no sleep), applies the window
//! (`gp100_guard::Window`, the rules of the in-wait watchdog) and reads PMU CPUCTL.
//!
//! On a breach, still in the timer callback and without any lock: stop the PMU (the first half of
//! `reset_pmu`: Nouveau gm200_flcn_disable, then the PMU bit of NV_PMC_ENABLE cleared), put both
//! regulators back to the kept setting (`gp100_guard::restore`: the one whose voltage must come
//! down first; `gp100_way_back`: the voltage of the highest clock that may run), read back and
//! verify, then latch `TRIPPED`. The
//! process-context path sees the latch at its next check, sends nothing more and fails; teardown
//! then retires the guard (cancel joins the callback) and completes the PMU reset as before.
//!
//! A PMU found halted (CPUCTL bit 4) is first dumped (`gp100_halt::capture` through the same
//! lock-free accessors, into the record: falcon registers, error registers, queue positions,
//! ICD registers, PC trace), then latches `HALTED` and the guard goes on watching the PWM
//! (`restore_on_halt` makes it a full trip instead, the stage 3 policy). A failed register read
//! (device removed) latches `LOST` and ends the passes.
//!
//! Lifetime: the timer payload holds a `GpuLease` (GPU storage, PCI owner, BAR0 mapping and the
//! module stay pinned), and `Data` is freed only after `NanoTimer::close` has joined the callback.
//! If close fails, both are leaked deliberately (the module stays pinned, the callback stays
//! valid).
use core::{
    cell::UnsafeCell,
    ffi::c_void,
    ptr::NonNull,
    sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering},
};

use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    gp100_guard::{
        self, pace, state, Breach, Restored, Setting, Window, CPUCTL_HALTED, MAX_WATCHED,
    },
    gp100_halt,
    registers::RegisterIo,
};

use super::super::{
    nv_rs_bringup_note, nv_rs_rom_buffer_alloc, nv_rs_rom_buffer_free, PMC_ENABLE, PMU,
};
use super::rtos::note;
use super::PMC_ENABLE_PMU;
use crate::{
    gpu::GpuLease,
    nano_timer::{self, NanoTimer},
};

unsafe extern "C" {
    fn nv_rs_pci_read32_irq(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_write32_irq(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_nano_start(timer: *mut c_void, ns: u64) -> i32;
    fn nv_rs_clock_monotonic_ns() -> u64;
    fn nv_rs_copy_owned(destination: *mut c_void, source: *const c_void, bytes: usize);
}

/// Requested time between two passes (the timer is re-armed at the end of each pass).
pub(crate) const PERIOD_NS: u64 = 1_000_000;
/// The hand-shake's bound (`Guard::fast_now`): the pace back at `PERIOD_NS` with two passes
/// completed after the switch, or the request is not sent.
const PACE_WAIT_NS: u64 = 5_000_000;
/// The hand-shake re-arms the timer for an immediate pass at most this often.
const PACE_KICK_NS: u64 = 200_000;
/// Trip code of a halt handled as a full trip (`restore_on_halt`).
const CODE_HALTED: u32 = 0x20;

/// What the callback saw. Written only by the callback; read by process context only after
/// `close` has joined it.
struct Record {
    passes: u32,
    /// The longest gap before a pass that followed a fast re-arm (`PERIOD_NS`).
    max_gap_ns: u64,
    last_ns: u64,
    /// The period of the last re-arm (0 before the first: the start was at `PERIOD_NS`).
    last_period_ns: u64,
    /// Passes that followed a slow re-arm, and the longest gap before one.
    slow_passes: u32,
    slow_max_gap_ns: u64,
    /// Times a re-arm went from the fast to the slow period.
    slow_entries: u32,
    breach_index: u32,
    breach_code: u32,
    breach_pass: u32,
    breach_test: bool,
    seen: [u32; MAX_WATCHED],
    cpuctl: u32,
    pmc_after: u32,
    restored: Restored,
    restored_to: Setting,
    detect_ns: u64,
    stopped_ns: u64,
    restored_ns: u64,
    halt_cpuctl: u32,
    halt_pass: u32,
    halt_ns: u64,
    /// The halt dump (`gp100_halt`), read before the trip; valid once `Data::dumped` is set.
    dump: [u32; gp100_halt::WORDS],
    /// Time the dump took.
    dump_ns: u64,
    lost_error: i32,
    lost_pass: u32,
}

/// The guard's storage: zeroed kernel memory filled in place (all fields are valid when zero).
struct Data {
    pci: *mut c_void,
    /// The C timer, for the callback's re-arm.
    timer: AtomicPtr<c_void>,
    /// `gp100_guard::state` bits.
    state: AtomicU32,
    closing: AtomicBool,
    window: Window,
    /// What a trip puts back (`Setting::word`), from process context (`Guard::keep`).
    kept: AtomicU32,
    /// The trip test's window (`gp100_pmu_guard_test`, `gp100_pmu_guard_test_rail`), used from
    /// `test_at_ns` (0: off).
    test_window: Window,
    test_at_ns: u64,
    restore_on_halt: bool,
    started_ns: u64,
    /// `gp100_pmu_guard_idle_ms` (0: off, the pace is always `PERIOD_NS`).
    idle_ms: u32,
    /// Process context: the card is at the plan's idle point through a verified idle move.
    at_idle: AtomicBool,
    /// Process context: a request that can move a clock or a rail is about to go or in flight.
    request: AtomicBool,
    /// Passes that completed every check and re-armed the timer (the hand-shake's evidence).
    done: AtomicU32,
    /// Set (Release) once the halt dump is complete; the dump is never written again.
    dumped: AtomicBool,
    record: UnsafeCell<Record>,
}

/// The timer callback: a pointer to `Data`, which outlives every callback (freed after close).
pub(crate) struct Shared(NonNull<Data>);

// SAFETY: `Data` is shared between the callback and process context through atomics; the record
// is written by the callback only and read after the callback was joined.
unsafe impl Sync for Shared {}

fn now_ns() -> u64 {
    unsafe { nv_rs_clock_monotonic_ns() }
}

fn read(pci: *mut c_void, offset: u32) -> Result<u32, i32> {
    let mut value = 0;
    match unsafe { nv_rs_pci_read32_irq(pci, u64::from(offset), &mut value) } {
        0 => Ok(value),
        error => Err(error),
    }
}

fn write(pci: *mut c_void, offset: u32, value: u32) -> Result<(), i32> {
    match unsafe { nv_rs_pci_write32_irq(pci, u64::from(offset), value) } {
        0 => Ok(()),
        error => Err(error),
    }
}

fn masked(pci: *mut c_void, offset: u32, mask: u32, value: u32) -> Result<(), i32> {
    let previous = read(pci, offset)?;
    write(pci, offset, (previous & !mask) | (value & mask))
}

/// The lock-free interrupt accessors as `RegisterIo`, for `gp100_guard::restore`.
struct IrqIo(*mut c_void);

impl RegisterIo for IrqIo {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        read(self.0, offset).map_err(|_| NvStatus(0xffff))
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        write(self.0, offset, value).map_err(|_| NvStatus(0xffff))
    }
}

unsafe impl nano_timer::Callback for Shared {
    fn fire(&self) {
        // SAFETY: see `Shared`.
        let data = unsafe { self.0.as_ref() };
        if data.closing.load(Ordering::Acquire) {
            return;
        }
        let record = unsafe { &mut *data.record.get() };
        let pci = data.pci;
        let now = now_ns();
        record.passes = record.passes.wrapping_add(1);
        let gap = now.wrapping_sub(record.last_ns);
        if record.last_period_ns > PERIOD_NS {
            record.slow_passes = record.slow_passes.wrapping_add(1);
            record.slow_max_gap_ns = record.slow_max_gap_ns.max(gap);
        } else {
            record.max_gap_ns = record.max_gap_ns.max(gap);
        }
        record.last_ns = now;
        let test = data.test_at_ns != 0 && now >= data.test_at_ns;
        let window = if test { &data.test_window } else { &data.window };
        let watched = window.watched();
        let mut values = [0u32; MAX_WATCHED];
        for (value, entry) in values.iter_mut().zip(watched) {
            match read(pci, entry.register) {
                Ok(word) => *value = word,
                Err(error) => return lost(data, record, error),
            }
        }
        if let Some(breach) = window.check(&values[..watched.len()]) {
            return trip(data, record, breach, test, &values, now);
        }
        let cpuctl = match read(pci, PMU + 0x100) {
            Ok(word) => word,
            Err(error) => return lost(data, record, error),
        };
        if cpuctl & CPUCTL_HALTED != 0 && data.state.load(Ordering::Relaxed) & state::HALTED == 0 {
            record.halt_cpuctl = cpuctl;
            record.halt_pass = record.passes;
            record.halt_ns = now.wrapping_sub(data.started_ns);
            // The evidence first: the trip below disables the PMU, after which its registers
            // read 0xbadf1201. The PMU is halted, so it drives nothing meanwhile.
            gp100_halt::capture(&mut IrqIo(pci), &mut record.dump);
            record.dump_ns = now_ns().wrapping_sub(now);
            data.dumped.store(true, Ordering::Release);
            data.state.fetch_or(state::HALTED, Ordering::Release);
            if data.restore_on_halt {
                let breach = Breach {
                    index: MAX_WATCHED,
                    code: CODE_HALTED,
                };
                return trip(data, record, breach, false, &values, now);
            }
        }
        // The next period: `PERIOD_NS` unless every condition of the slow pace holds now
        // (`pace::period_ns`; parameter 0 always gives `PERIOD_NS`).
        let period = pace::period_ns(
            data.idle_ms,
            data.at_idle.load(Ordering::SeqCst),
            data.request.load(Ordering::SeqCst),
            data.state.load(Ordering::SeqCst),
            data.test_at_ns != 0,
        );
        if period > PERIOD_NS && record.last_period_ns <= PERIOD_NS {
            record.slow_entries = record.slow_entries.wrapping_add(1);
        }
        record.last_period_ns = period;
        let timer = data.timer.load(Ordering::Acquire);
        if !timer.is_null() {
            // Every check of this pass is done: the evidence for `Guard::fast_now`.
            data.done.fetch_add(1, Ordering::SeqCst);
            // Refused (non-zero) once cancel or close began: the passes end.
            let _ = unsafe { nv_rs_nano_start(timer, period) };
        }
    }
}

fn lost(data: &Data, record: &mut Record, error: i32) {
    record.lost_error = error;
    record.lost_pass = record.passes;
    data.state.fetch_or(state::LOST, Ordering::Release);
}

/// The trip action, in the timer callback: stop the PMU, put the kept setting back, verify, latch.
/// No lock, no sleep; the timer is not re-armed.
fn trip(
    data: &Data,
    record: &mut Record,
    breach: Breach,
    test: bool,
    values: &[u32; MAX_WATCHED],
    now: u64,
) {
    let pci = data.pci;
    record.detect_ns = now;
    record.breach_index = breach.index as u32;
    record.breach_code = breach.code;
    record.breach_pass = record.passes;
    record.breach_test = test;
    record.seen = *values;
    record.cpuctl = read(pci, PMU + 0x100).unwrap_or(u32::MAX);
    // Stop the PMU first so nothing drives the regulator while it is restored: Nouveau
    // gm200_flcn_disable (ITFEN bits 1:0 cleared, all interrupts masked), then the PMU held in
    // reset through NV_PMC_ENABLE (gk104_mc_reset: bit 13), as the first half of `reset_pmu`.
    let _ = masked(pci, PMU + 0x048, 3, 0);
    let _ = write(pci, PMU + 0x014, u32::MAX);
    let _ = masked(pci, PMC_ENABLE, PMC_ENABLE_PMU, 0);
    record.pmc_after = read(pci, PMC_ENABLE).unwrap_or(u32::MAX);
    record.stopped_ns = now_ns();
    // Both regulators back to the kept setting, the one whose voltage must come down first.
    let kept = Setting::from_word(data.kept.load(Ordering::Acquire));
    record.restored = gp100_guard::restore(&mut IrqIo(pci), &data.window, kept);
    record.restored_to = kept;
    record.restored_ns = now_ns();
    data.state.fetch_or(state::TRIPPED, Ordering::Release);
}

/// A copyable view of the latch for the transport provider (`FbqIo`). Valid while the guard
/// exists: the guard is retired only by `Rtos` methods that run after the provider is gone.
#[derive(Clone, Copy)]
pub(crate) struct Latch(Option<NonNull<Data>>);

impl Latch {
    pub(crate) const NONE: Self = Self(None);

    /// The latched `gp100_guard::state` bits (0: not latched).
    pub(crate) fn latched(&self) -> u32 {
        self.0.map_or(0, |data| unsafe {
            data.as_ref().state.load(Ordering::Acquire) & state::LATCHED
        })
    }

    /// MSGQ head and tail as the guard read them when it found the PMU halted (before the
    /// trip), if it did. The dump is complete before `dumped` is set and never written again.
    pub(crate) fn halt_msgq(&self) -> Option<(u32, u32)> {
        let data = unsafe { self.0?.as_ref() };
        if !data.dumped.load(Ordering::Acquire) {
            return None;
        }
        Some(gp100_halt::msgq(unsafe { &(*data.record.get()).dump }))
    }
}

/// The running guard of one RTOS cycle.
pub(crate) struct Guard {
    timer: NanoTimer<Shared>,
    data: NonNull<Data>,
}

impl Guard {
    /// Copies the window (both regulators, built at arm) and starts the passes, the first one
    /// `PERIOD_NS` from now. With `test_ms` non-zero, `test_ms` milliseconds from now the guard
    /// switches to a test window in which the unchanged reading is out of window: the PWM duty
    /// cap one below the snapshot's duty (`test_rail` 0) or the GPIO-VID floor one above the
    /// snapshot's code (`test_rail` 1). A trip goes back to the boot setting until `keep`.
    /// Process context.
    #[inline(never)]
    pub(crate) fn start(
        lease: GpuLease,
        pci: *mut c_void,
        window: &Window,
        test_ms: u32,
        test_rail: u32,
        restore_on_halt: bool,
        idle_ms: u32,
    ) -> Result<Self, i32> {
        let raw = unsafe { nv_rs_rom_buffer_alloc(core::mem::size_of::<Data>()) };
        let data = NonNull::new(raw.cast::<Data>()).ok_or(-12)?;
        let free = || unsafe { nv_rs_rom_buffer_free(data.as_ptr().cast()) };
        let started = now_ns();
        // Field by field into the zeroed allocation.
        unsafe {
            let d = data.as_ptr();
            (&raw mut (*d).pci).write(pci);
            let bytes = core::mem::size_of::<Window>();
            let source = (window as *const Window).cast();
            nv_rs_copy_owned((&raw mut (*d).window).cast(), source, bytes);
            nv_rs_copy_owned((&raw mut (*d).test_window).cast(), source, bytes);
            let test = &mut *(&raw mut (*d).test_window);
            let armed = match test_rail {
                _ if test_ms == 0 => false,
                0 => gp100_guard::test_cap(window.duty_snapshot())
                    .map(|cap| test.set_pwm_cap(cap))
                    .is_some(),
                1 => gp100_guard::test_floor(window.vid_code())
                    .map(|floor| test.set_vid_floor(floor))
                    .is_some(),
                _ => false,
            };
            if armed {
                (&raw mut (*d).test_at_ns).write(started + u64::from(test_ms) * 1_000_000);
            }
            (&raw mut (*d).kept).write(AtomicU32::new(window.boot().word()));
            (&raw mut (*d).restore_on_halt).write(restore_on_halt);
            (&raw mut (*d).started_ns).write(started);
            (&raw mut (*d).idle_ms).write(idle_ms);
            (*(*d).record.get()).last_ns = started;
        }
        let mut timer = match unsafe { NanoTimer::create(lease, Shared(data)) } {
            Ok(timer) => timer,
            Err(failure) => {
                free();
                return Err(failure.error);
            }
        };
        let handle = timer.raw().map_or(core::ptr::null_mut(), NonNull::as_ptr);
        unsafe { data.as_ref() }.timer.store(handle, Ordering::Release);
        if let Err(error) = timer.start_relative(PERIOD_NS) {
            return match timer.close() {
                Ok(()) => {
                    free();
                    Err(error)
                }
                Err(_) => {
                    core::mem::forget(timer);
                    Err(error)
                }
            };
        }
        let test_at = unsafe { data.as_ref() }.test_at_ns;
        note_start(pci, test_ms, test_rail, test_at != 0, unsafe { data.as_ref() });
        Ok(Self { timer, data })
    }

    pub(crate) fn latch(&self) -> Latch {
        Latch(Some(self.data))
    }

    /// What a trip puts back from now on. Process context.
    pub(crate) fn keep(&self, setting: Setting) {
        // SAFETY: the data is freed only by `retire`, which takes the guard.
        let data = unsafe { self.data.as_ref() };
        data.kept.store(setting.word(), Ordering::Release);
    }

    /// The card arrived at the plan's idle point through a verified idle move: the pace may go
    /// slow (`pace::period_ns` decides in every pass). Notes `GUARD_SLOW` on the change. No-op
    /// with the parameter off. Process context.
    pub(crate) fn idle_point(&self) {
        let data = unsafe { self.data.as_ref() };
        if data.idle_ms == 0 {
            return;
        }
        data.request.store(false, Ordering::SeqCst);
        if !data.at_idle.swap(true, Ordering::SeqCst) {
            let done = data.done.load(Ordering::SeqCst);
            unsafe { nv_rs_bringup_note(data.pci, note::GUARD_SLOW, data.idle_ms) };
            unsafe { nv_rs_bringup_note(data.pci, note::GUARD_SLOW, done) };
        }
    }

    /// True while the pace may be slow: the parameter on and the card at its verified idle
    /// point, no `fast_now` since. Hold sampling asks before it sends anything
    /// (`Rtos::hold_sample`). Process context.
    pub(crate) fn idle_pace(&self) -> bool {
        let data = unsafe { self.data.as_ref() };
        data.idle_ms != 0 && data.at_idle.load(Ordering::SeqCst)
    }

    /// The request that `fast_now` allowed has finished (sent or not). The pace stays fast
    /// until the next `idle_point`. Process context.
    pub(crate) fn request_done(&self) {
        let data = unsafe { self.data.as_ref() };
        data.request.store(false, Ordering::SeqCst);
    }

    /// The hand-shake before a request that can move a clock or a rail: the pace back to
    /// `PERIOD_NS` (`request` set, `at_idle` cleared), the timer re-armed for an immediate pass,
    /// then a bounded wait (`PACE_WAIT_NS`) until two passes completed after the switch, so at
    /// least one whole pass began after it, saw the request and re-armed at `PERIOD_NS`. The
    /// re-arm is repeated (`PACE_KICK_NS`): a pass running during the switch may have re-armed
    /// at the slow period after the first one. Err (the request must not be sent) on a
    /// timeout, a latched guard or a refused re-arm. With the parameter off: Ok at once,
    /// nothing changes. Process context (busy wait, no sleep).
    pub(crate) fn fast_now(&self) -> Result<(), i32> {
        let data = unsafe { self.data.as_ref() };
        if data.idle_ms == 0 {
            return Ok(());
        }
        data.request.store(true, Ordering::SeqCst);
        let was_idle = data.at_idle.swap(false, Ordering::SeqCst);
        let start = data.done.load(Ordering::SeqCst);
        let begun = now_ns();
        let timer = data.timer.load(Ordering::Acquire);
        let mut kicked: Option<u64> = None;
        let failure = loop {
            let seen = data.done.load(Ordering::SeqCst).wrapping_sub(start);
            if data.state.load(Ordering::SeqCst) & state::LATCHED != 0 {
                break (2, seen);
            }
            if seen >= 2 {
                if was_idle {
                    let us = (now_ns().wrapping_sub(begun) / 1000) as u32;
                    unsafe { nv_rs_bringup_note(data.pci, note::GUARD_FAST, us) };
                    unsafe { nv_rs_bringup_note(data.pci, note::GUARD_FAST, seen) };
                }
                return Ok(());
            }
            let now = now_ns();
            if now.wrapping_sub(begun) >= PACE_WAIT_NS {
                break (1, seen);
            }
            if kicked.is_none_or(|at| now.wrapping_sub(at) >= PACE_KICK_NS) {
                // `nv_rs_nano_start` takes the timer's state lock with interrupts off and
                // restarts the armed hrtimer (hrtimer_start removes and re-queues it); refused
                // once cancel or close began.
                if timer.is_null() || unsafe { nv_rs_nano_start(timer, 0) } != 0 {
                    break (3, seen);
                }
                kicked = Some(now);
            }
            core::hint::spin_loop();
        };
        let (code, seen) = failure;
        let us = (now_ns().wrapping_sub(begun) / 1000) as u32;
        unsafe { nv_rs_bringup_note(data.pci, note::GUARD_PACE_FAILED, code) };
        unsafe { nv_rs_bringup_note(data.pci, note::GUARD_PACE_FAILED, us) };
        unsafe { nv_rs_bringup_note(data.pci, note::GUARD_PACE_FAILED, seen) };
        Err(-5)
    }

    /// Stops the passes (cancel joins a running callback), notes what the guard saw, frees it.
    /// Returns the final state bits. Process context. A failed close leaks the timer, its GPU
    /// lease and the data (the callback stays valid; the module stays pinned).
    #[inline(never)]
    pub(crate) fn retire(mut self) -> u32 {
        let data = unsafe { self.data.as_ref() };
        let pci = data.pci;
        data.closing.store(true, Ordering::Release);
        match self.timer.close() {
            Ok(()) => {
                let bits = data.state.load(Ordering::Acquire);
                note_end(data);
                unsafe { nv_rs_bringup_note(pci, note::GUARD_END, bits) };
                unsafe { nv_rs_bringup_note(pci, note::GUARD_END, 0) };
                unsafe { nv_rs_rom_buffer_free(self.data.as_ptr().cast()) };
                bits
            }
            Err(error) => {
                let bits = data.state.load(Ordering::Acquire);
                unsafe { nv_rs_bringup_note(pci, note::GUARD_END, bits) };
                unsafe { nv_rs_bringup_note(pci, note::GUARD_END, error as u32) };
                core::mem::forget(self);
                bits | state::LOST
            }
        }
    }
}

fn note_start(pci: *mut c_void, test_ms: u32, test_rail: u32, test_armed: bool, data: &Data) {
    unsafe {
        nv_rs_bringup_note(pci, note::GUARD_START, PERIOD_NS as u32);
        nv_rs_bringup_note(pci, note::GUARD_START, data.window.watched().len() as u32);
        // The trip test: the requested delay, or 0xffffffff when asked but not armed (duty 0).
        let test = match (test_ms, test_armed) {
            (0, _) => 0,
            (ms, true) => ms,
            (_, false) => u32::MAX,
        };
        nv_rs_bringup_note(pci, note::GUARD_START, test);
        nv_rs_bringup_note(pci, note::GUARD_START, test_rail);
    }
}

/// After the join: passes, the trip, the halt, a lost read.
fn note_end(data: &Data) {
    let pci = data.pci;
    let record = unsafe { &*data.record.get() };
    let bits = data.state.load(Ordering::Acquire);
    let us = |ns: u64| (ns / 1000).min(u64::from(u32::MAX)) as u32;
    let emit = |code, value| unsafe { nv_rs_bringup_note(pci, code, value) };
    emit(note::GUARD_PASSES, record.passes);
    emit(note::GUARD_PASSES, us(record.max_gap_ns));
    emit(
        note::GUARD_PASSES,
        (record.last_ns.wrapping_sub(data.started_ns) / 1_000_000) as u32,
    );
    if data.idle_ms != 0 {
        emit(note::GUARD_PACE, record.slow_passes);
        emit(note::GUARD_PACE, us(record.slow_max_gap_ns));
        emit(note::GUARD_PACE, record.slow_entries);
        emit(note::GUARD_PACE, data.idle_ms);
    }
    if bits & state::TRIPPED != 0 {
        emit(
            note::GUARD_TRIP,
            (u32::from(record.breach_test) << 16) | (record.breach_index << 8) | record.breach_code,
        );
        emit(note::GUARD_TRIP, record.breach_pass);
        emit(note::GUARD_TRIP, record.cpuctl);
        for &word in &record.seen[..data.window.watched().len()] {
            emit(note::GUARD_TRIP, word);
        }
        let restored = &record.restored;
        emit(note::GUARD_RESTORE, u32::from(record.pmc_after & PMC_ENABLE_PMU == 0));
        emit(note::GUARD_RESTORE, u32::from(restored.vid_first));
        emit(note::GUARD_RESTORE, restored.failed);
        emit(note::GUARD_RESTORE, restored.verify);
        emit(
            note::GUARD_RESTORE,
            restored.pins | (u32::from(restored.triggered) << 8) | (restored.pins_after << 16),
        );
        emit(
            note::GUARD_RESTORE,
            record.stopped_ns.wrapping_sub(record.detect_ns) as u32,
        );
        emit(
            note::GUARD_RESTORE,
            record.restored_ns.wrapping_sub(record.detect_ns) as u32,
        );
        emit(note::GUARD_RESTORE, record.restored_to.word());
    }
    if bits & state::HALTED != 0 {
        emit(note::GUARD_HALT, record.halt_cpuctl);
        emit(note::GUARD_HALT, record.halt_pass);
        emit(note::GUARD_HALT, (record.halt_ns / 1_000_000) as u32);
    }
    if data.dumped.load(Ordering::Acquire) {
        super::rtos::note_halt_dump(pci, 1, us(record.dump_ns), &record.dump);
    }
    if bits & state::LOST != 0 {
        emit(note::GUARD_LOST, record.lost_error as u32);
        emit(note::GUARD_LOST, record.lost_pass);
    }
}
