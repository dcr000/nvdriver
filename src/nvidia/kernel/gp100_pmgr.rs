//! GP100 board power through NVIDIA's PMU firmware (module parameter `gp100_pmgr`, report 37):
//! the kernel side of `nv_rs_core::gpu::gp100_pmgr`. Child module of `gm200::rtos`
//! (gp100_pmu.rs).
//!
//! With `gp100_pmgr=1` and the card's built-in clock plan (mode 4, step 15, `gp100_pmu_perf`):
//! the five PMGR SETs at their stock place in the plan (`replay_with`), PMGR_LOAD once the card
//! check passed and rung 0 arrived (`plan_climb`), then while the plan holds a status GET of
//! class 0x28 from the park loop's once-a-second wake (`Gp100Hold::power`), and the unload after
//! the last point (`release`). The first answer that is not status 0, or none at all, ends PMGR
//! for the module's life (one kernel line); the plan goes on. So does a PMU halt or guard trip
//! once a PMGR request went out (`pmgr_halted`), so the bring-up's retry comes up without PMGR.
//!
//! After PMGR_LOAD the card stays at rung 0 for `LOAD_SETTLE_MS` with nothing sent. Bit 1 of
//! the parameter (`PARAM_THERM`) adds stock's THERM function 2 around PMGR; bits 2..4 leave
//! out the last SETs (`PARAM_NO_POLICIES` and on, the bisect of report 37 addendum B). The power monitors'
//! I2C port words are noted (reads only) before the SETs, before PMGR_LOAD and after a halt.

use core::{
    ffi::c_void,
    sync::atomic::{AtomicBool, Ordering},
};

use nv_rs_core::gpu::{
    gp100_halt,
    gp100_pmgr::{self as pg, Pmgr},
    gp100_replay::{self, Image, Member, Request, Source},
    pmu_fbq,
};

use crate::gpu::LockedGpuRegisters;

use super::super::super::{nv_rs_rom_buffer_alloc, nv_rs_rom_buffer_free, Aperture};
use super::{note, Posting, Rtos, Summary};

unsafe extern "C" {
    fn nv_rs_gp100_pmgr() -> u32;
    fn nv_rs_gp100_pmgr_log(pci: *mut c_void, kind: u32, a: u32, b: u32, c: u32);
}

/// Log kinds (`nv_rs_gp100_pmgr_log`).
mod log {
    /// Not started: why (1 a parameter value with an unknown bit or without bit 0, 2 stopped
    /// earlier in this module's life, 3 not the plan's settings, 4 no plan for this card), the
    /// parameter, `gp100_pmu_step`.
    pub(super) const OFF: u32 = 1;
    /// The SETs answered 0: the SETs left out (`Options::leave`).
    pub(super) const SETS: u32 = 2;
    /// PMGR_LOAD answered 0: the SETs left out (`Options::leave`).
    pub(super) const LOADED: u32 = 3;
    /// The first reading: mW, the mask word, channel 0's first word.
    pub(super) const FIRST: u32 = 4;
    /// Stopped: stock index, function, status (0x1_0000 | status: the transport refused or
    /// failed; 0x2_0000: the transport stopped; 0x3_0000 | code: not built from the image).
    pub(super) const STOP: u32 = 5;
    /// The unload answered 0.
    pub(super) const UNLOADED: u32 = 6;
    /// The first reading outside the window: mW, the mask word, channel 0's first word.
    pub(super) const WINDOW: u32 = 7;
    /// Dropped after a PMU halt or guard trip: 1 after PMGR_LOAD (0 after SETs only), the
    /// latch bits (1 tripped, 2 halted), the phase.
    pub(super) const DROPPED: u32 = 8;
    /// THERM function 2 answered: its body (1 after PMGR_LOAD, 0 before the unload).
    pub(super) const THERM: u32 = 9;
}

/// `note::PMGR_PORT` moments.
const PORT_BEFORE_SETS: u32 = 1;
const PORT_BEFORE_LOAD: u32 = 2;
const PORT_AFTER_HALT: u32 = 3;

/// Status GETs noted (`note::PMGR`) while they answer 0: the first ones only, so that a day of
/// once-a-second readings does not fill the kernel log (any other status is always noted).
const GETS_NOTED: u32 = 3;

/// `Rtos::pmgr_noted` bits.
const NOTED_FIRST: u8 = 1;
const NOTED_WINDOW: u8 = 2;

/// Set by the first stop; read at every start (the module's life).
static STOPPED: AtomicBool = AtomicBool::new(false);

fn log(pci: *mut c_void, kind: u32, a: u32, b: u32, c: u32) {
    unsafe { nv_rs_gp100_pmgr_log(pci, kind, a, b, c) };
}

/// The state a bring-up starts in, and the experiment options: `gp100_pmgr` bit 0 with the
/// plan's settings (mode 4, step 15 without `STEP_PMGR`) and the card's built-in plan
/// (`has_plan`: the ladder board at an address with a plan), and no stop earlier in this
/// module's life.
pub(super) fn start(
    pci: *mut c_void,
    mode: u32,
    step: u32,
    has_plan: bool,
) -> (Pmgr, pg::Options) {
    let off = (Pmgr::Off, pg::Options::default());
    let parameter = unsafe { nv_rs_gp100_pmgr() };
    let options = match pg::options(parameter) {
        Ok(None) => return off,
        Ok(Some(options)) => Some(options),
        Err(_) => None,
    };
    let point = gp100_replay::steps(step).map(|steps| steps.point);
    let plan_settings = mode == 4
        && point == Some(gp100_replay::LADDER_POINT)
        && step & gp100_replay::STEP_PMGR == 0;
    let why = if options.is_none() {
        1
    } else if STOPPED.load(Ordering::Acquire) {
        2
    } else if !plan_settings {
        3
    } else if !has_plan {
        4
    } else {
        0
    };
    match options {
        Some(options) if why == 0 => (Pmgr::start(true), options),
        _ => {
            log(pci, log::OFF, why, parameter, step);
            off
        }
    }
}

/// `note::PMGR_PORT`: the moment, then the port words (reads only).
fn note_port(pci: *mut c_void, guard: &mut LockedGpuRegisters, moment: u32) {
    note(pci, note::PMGR_PORT, moment);
    for &address in &gp100_halt::PORT {
        note(pci, note::PMGR_PORT, guard.read(address).unwrap_or(u32::MAX));
    }
}

impl Rtos {
    /// One PMGR request; its answer moves `pmgr` on (`Pmgr::answered`). True when answered 0.
    /// A stop is noted, logged and kept for the module's life.
    fn pmgr_query(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &Request,
        bytes: &mut [u8],
    ) -> Result<bool, i32> {
        let status = self.pmgr_post(aperture, transport, request, bytes)?;
        self.pmgr_answered(request, status);
        Ok(status == 0)
    }

    /// One request on the low-priority queue, its answer noted (`note::PMGR`): the status, or
    /// 0x2_0000 when the transport stopped.
    fn pmgr_post(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &Request,
        bytes: &mut [u8],
    ) -> Result<u32, i32> {
        let mut summary = Summary::default();
        // The status GET (class 0x28, the 1 Hz board power reading) reads only: it may go
        // out at the slow pace. Every other PMGR request (SETs, LOAD, UNLOAD, THERM) is taken
        // as one that can move a clock or a rail.
        let plain = Posting {
            queue: pmu_fbq::Queue::Low,
            short: false,
            expect: 0,
            moves: request.stock != pg::STATUS.stock,
            pmgr: true,
        };
        let scratch = usize::from(request.scratch);
        let status = self.query_on(aperture, transport, bytes, scratch, &mut summary, plain)?;
        let stopped = status == 0 && summary.stopped;
        let status = if stopped { pg::STATUS_TRANSPORT_STOPPED } else { status };
        let get = request.stock == pg::STATUS.stock && status == 0;
        if !get || self.pmgr_gets < GETS_NOTED {
            note(self.pci, note::PMGR, u32::from(request.stock) << 24 | status & 0xff_ffff);
        }
        if get {
            self.pmgr_gets = self.pmgr_gets.saturating_add(1);
        }
        Ok(status)
    }

    fn pmgr_answered(&mut self, request: &Request, status: u32) {
        let next = self.pmgr.answered(request.stock, status);
        if next == Pmgr::Stopped {
            self.pmgr_stop(request, status);
        } else {
            self.pmgr = next;
        }
    }

    /// No more PMGR requests for the module's life, one kernel line.
    fn pmgr_stop(&mut self, request: &Request, status: u32) {
        STOPPED.store(true, Ordering::Release);
        self.pmgr = Pmgr::Stopped;
        self.pmgr_last_mw = None;
        let (stock, function) = (u32::from(request.stock), u32::from(request.function));
        log(self.pci, log::STOP, stock, function, status);
    }

    /// A check saw the guard latched (`latched`: 1 tripped, 2 halted) or process context
    /// tripped it, in `phase`. Once a PMGR request went out, PMGR is dropped for the module's
    /// life, so the retry of the bring-up comes up without it; the port words are noted.
    pub(super) fn pmgr_halted(&mut self, guard: &mut LockedGpuRegisters, latched: u32, phase: u32) {
        if !self.pmgr.sent() {
            return;
        }
        let loaded = u32::from(self.pmgr.loaded());
        STOPPED.store(true, Ordering::Release);
        self.pmgr = Pmgr::Stopped;
        self.pmgr_last_mw = None;
        note_port(self.pci, guard, PORT_AFTER_HALT);
        log(self.pci, log::DROPPED, loaded, latched, phase);
    }

    /// THERM function 2 (`PARAM_THERM`): any answer but 0 stops PMGR as a PMGR request does.
    fn pmgr_therm(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &Request,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<(), i32> {
        let bytes = pg::build(request, buffer);
        let status = self.pmgr_post(aperture, transport, request, bytes)?;
        if status != 0 {
            self.pmgr_stop(request, status);
        } else {
            let body = u32::from(request.pokes.first().map_or(0, |&(_, value)| value));
            log(self.pci, log::THERM, body, 0, 0);
        }
        Ok(())
    }

    /// A PMGR SET of the plan (`Pmgr::wants`), member and request from the image. Before the
    /// first, the status GET's header is taken from SET #8's record. A SET the bisect leaves
    /// out moves the sequence on with nothing sent (`note::PMGR` status 0x4_0000).
    pub(super) fn pmgr_set(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &Request,
        image: &Image<'_>,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<(), i32> {
        if request.stock == pg::FIRST_SET {
            note_port(self.pci, aperture.guard, PORT_BEFORE_SETS);
            if let Err(code) = self.pmgr_status_head(image) {
                self.pmgr_answered(request, 0x3_0000 | code);
                return Ok(());
            }
        }
        if !self.pmgr_options.sends(request.stock) {
            note(self.pci, note::PMGR, u32::from(request.stock) << 24 | 0x4_0000);
            self.pmgr = self.pmgr.answered(request.stock, 0);
            self.pmgr_sets_done();
            return Ok(());
        }
        let member = match gp100_replay::member_of(request, image) {
            Ok(Some(member)) => member,
            other => {
                let code = other.err().map_or(0, |error| error.code());
                self.pmgr_answered(request, 0x3_0000 | code);
                return Ok(());
            }
        };
        self.write_member(aperture, &member)?;
        note(self.pci, note::REPLAY_MEMBER_CRC, member.offset);
        note(self.pci, note::REPLAY_MEMBER_CRC, member.crc32());
        let built = match gp100_replay::build_request(request, image, None, buffer) {
            Ok(built) => built,
            Err(error) => {
                self.pmgr_answered(request, 0x3_0000 | error.code());
                return Ok(());
            }
        };
        if self.pmgr_query(aperture, transport, request, built)? {
            self.pmgr_sets_done();
        }
        Ok(())
    }

    /// The SETs line, once every SET was answered or left out.
    fn pmgr_sets_done(&mut self) {
        if self.pmgr == Pmgr::Set {
            log(self.pci, log::SETS, u32::from(self.pmgr_options.leave), 0, 0);
        }
    }

    /// The status GET's region header: the E32 group header of SET #8 (`gp100_pmgr::STATUS`).
    fn pmgr_status_head(&mut self, image: &Image<'_>) -> Result<(), u32> {
        let member = gp100_replay::member_of(&pg::STATUS, image).map_err(|error| error.code())?;
        let head = member.map(|member| member.head).unwrap_or(&[]);
        if head.len() != pg::STATUS_HEAD_BYTES {
            return Err(0xff);
        }
        for (byte, &value) in self.pmgr_head.iter_mut().zip(head) {
            *byte = core::hint::black_box(value);
        }
        Ok(())
    }

    /// PMGR_LOAD, when every SET was answered 0 (stock's #137, after its first point); with
    /// `PARAM_THERM` THERM function 2 body 1 next (stock's #138). Then `LOAD_SETTLE_MS` at
    /// rung 0 with nothing sent and the guard checked (a halt there fails the climb at the
    /// lowest point).
    pub(super) fn pmgr_load(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<(), i32> {
        if !self.pmgr.wants(pg::LOAD.stock) {
            return Ok(());
        }
        note_port(self.pci, aperture.guard, PORT_BEFORE_LOAD);
        let request = pg::build(&pg::LOAD, buffer);
        if !self.pmgr_query(aperture, transport, &pg::LOAD, request)? {
            return Ok(());
        }
        log(self.pci, log::LOADED, u32::from(self.pmgr_options.leave), 0, 0);
        if self.pmgr_options.therm {
            self.pmgr_therm(aperture, transport, &pg::THERM_ON, buffer)?;
        }
        self.dwell(aperture, pg::LOAD_SETTLE_MS)
    }

    /// The PMGR unload after the last point (stock's #168), when PMGR_LOAD was answered.
    pub(super) fn pmgr_unload(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<(), i32> {
        self.pmgr_last_mw = None;
        if !self.pmgr.loaded() || !transport.is_ready() || transport.has_failed() {
            return Ok(());
        }
        if self.pmgr_options.therm {
            // Stock's #167 (THERM function 2, body 0) comes right before its PMGR unload.
            self.pmgr_therm(aperture, transport, &pg::THERM_OFF, buffer)?;
            if !self.pmgr.loaded() {
                return Ok(());
            }
        }
        let request = pg::build(&pg::UNLOAD, buffer);
        if self.pmgr_query(aperture, transport, &pg::UNLOAD, request)? {
            log(self.pci, log::UNLOADED, 0, 0, 0);
        }
        Ok(())
    }

    /// Board power (mW) from a status GET, while the plan holds with PMGR loaded and SET #8
    /// sent (None otherwise, or for a reading outside 0..=300 W). A limit move in its watch keeps the
    /// last reading and sends nothing. Called from `Gp100Hold::power` under the register lock
    /// and the PRAMIN window.
    pub(crate) fn pmgr_power(&mut self, aperture: &mut Aperture<'_>) -> Option<u32> {
        if !self.holding || !self.pmgr.loaded() || !self.pmgr_options.reads() {
            return None;
        }
        if self.transport.is_null() || self.tripped() {
            return None;
        }
        if self.watching() {
            return self.pmgr_last_mw;
        }
        let transport = unsafe { &mut *self.transport };
        if !transport.is_ready() || transport.has_failed() {
            return None;
        }
        let raw = unsafe { nv_rs_rom_buffer_alloc(gp100_replay::MAX_REQUEST) }.cast::<u8>();
        if raw.is_null() {
            return None;
        }
        let buffer = unsafe { &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>() };
        let read = self.pmgr_read(aperture, transport, buffer);
        unsafe { nv_rs_rom_buffer_free(raw.cast()) };
        self.pmgr_last_mw = read.ok().flatten();
        self.pmgr_last_mw
    }

    /// The first reading, taken by the bring-up as soon as the plan holds (`climb`), so
    /// that the first telemetry sample (`Gp100Hold::first_power`) has board power before the
    /// first client is let in. The tick's status GET a second early, with its checks (except
    /// the transport pointer: the bring-up's own transport is used). Status 0 goes on exactly
    /// as the tick's (`pmgr_answered`, the reading, its one-time log lines). Any other answer
    /// or an error changes nothing (`pg::first_read`): no reading, the PMGR state untouched,
    /// one `note::PMGR_FIRST_REFUSED` (none when the transport stopped); the tick tries again.
    pub(super) fn pmgr_first_read(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) {
        if !self.holding || !self.pmgr.loaded() || !self.pmgr_options.reads() {
            return;
        }
        if self.tripped() || self.watching() {
            return;
        }
        if !transport.is_ready() || transport.has_failed() {
            return;
        }
        let status = match self.pmgr_status_get(aperture, transport, buffer) {
            Ok(Some(status)) => status,
            Ok(None) => return,
            Err(code) => {
                note(self.pci, note::PMGR_FIRST_REFUSED, code as u32);
                return;
            }
        };
        match pg::first_read(status) {
            pg::FirstRead::Answered => {}
            pg::FirstRead::TransportStopped => return,
            pg::FirstRead::Refused => {
                note(self.pci, note::PMGR_FIRST_REFUSED, status);
                return;
            }
        }
        self.pmgr_answered(&pg::STATUS, status);
        match self.pmgr_status_reading(aperture) {
            Ok(reading) => self.pmgr_last_mw = reading,
            Err(code) => note(self.pci, note::PMGR_FIRST_REFUSED, code as u32),
        }
    }

    /// The last reading (mW; `pmgr_power`, `pmgr_first_read`), with nothing sent; None while
    /// PMGR is not loaded.
    pub(crate) fn pmgr_reading(&self) -> Option<u32> {
        self.pmgr_last_mw.filter(|_| self.pmgr.loaded())
    }

    /// The tick's status GET: `pmgr_status_get`, its answer moving `pmgr` on as every PMGR
    /// request's does, then the reading.
    fn pmgr_read(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<Option<u32>, i32> {
        let Some(status) = self.pmgr_status_get(aperture, transport, buffer)? else {
            return Ok(None);
        };
        self.pmgr_answered(&pg::STATUS, status);
        if status != 0 {
            return Ok(None);
        }
        self.pmgr_status_reading(aperture)
    }

    /// The status GET's region written and the GET posted (`pmgr_post`); its status, with
    /// `pmgr` not moved on. None when the GET has no region (nothing sent).
    fn pmgr_status_get(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<Option<u32>, i32> {
        let Source::Get { offset, size, .. } = pg::STATUS.source else {
            return Ok(None);
        };
        let head = self.pmgr_head;
        let member = Member {
            offset,
            size,
            head: &head,
        };
        self.write_member(aperture, &member)?;
        let request = pg::build(&pg::STATUS, buffer);
        self.pmgr_post(aperture, transport, &pg::STATUS, request).map(Some)
    }

    /// Board power from the status GET's region after an answer 0; the first reading and the
    /// first one outside the window are noted and logged once each (`pmgr_noted`).
    fn pmgr_status_reading(&mut self, aperture: &mut Aperture<'_>) -> Result<Option<u32>, i32> {
        let Source::Get { offset, .. } = pg::STATUS.source else {
            return Ok(None);
        };
        let base = self.surface + u64::from(offset);
        let mask = aperture.read(base + u64::from(pg::STATUS_MASK_AT))?;
        let channel = base + u64::from(pg::CHANNEL_AT);
        let first = aperture.read(channel)?;
        let power = aperture.read(channel + u64::from(pg::CHANNEL_POWER_AT))?;
        let reading = pg::board_mw(mask, first, power);
        let kind = match reading {
            Some(_) => (NOTED_FIRST, log::FIRST),
            None => (NOTED_WINDOW, log::WINDOW),
        };
        if self.pmgr_noted & kind.0 == 0 {
            self.pmgr_noted |= kind.0;
            note(self.pci, note::PMGR_READING, power);
            log(self.pci, kind.1, power, mask, first);
        }
        Ok(reading)
    }
}
