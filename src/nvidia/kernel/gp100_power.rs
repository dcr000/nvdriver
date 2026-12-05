//! Tesla P100 board power from its INA3221 monitors (module parameter `gp100_pwr_sensor`): the
//! kernel side of `nv_rs_core::gpu::gp100_power_sensor`.
//!
//! [`prepare`] runs in `serve_gp107_runtime` right after the runtime is activated (RM API lock
//! held): it checks the parameter, the board (10de:15f8) and the PMU plan, and reads the sensor
//! layout from the VBIOS through the PROM window (reads only). Nothing touches the I2C port there.
//! [`Gp100Power::tick`] runs in the runtime thread's once-a-second wake, before the RM API node
//! lock is tried and with no lock held, so a slow bus never holds an ioctl up: the first tick
//! watches the port (reads only), then probes; later ticks poll (mode 2). The power goes to
//! `update_live_telemetry`, which publishes it under the node lock.

use core::ffi::c_void;

use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::gp100_power_sensor::{self as ps, note, Layout, Poller};
use nv_rs_core::gpu::gp100_replay::STEP_PMGR;
use nv_rs_core::gpu::registers::RegisterIo;

unsafe extern "C" {
    fn nv_rs_gp100_pwr_sensor() -> u32;
    fn nv_rs_gp100_pmgr() -> u32;
    fn nv_rs_gp100_pwr_log(
        pci: *mut c_void,
        kind: u32,
        a: u32,
        b: u32,
        c: u32,
        d: u32,
        e: u32,
        f: u32,
    );
    fn nv_rs_pci_ids(pci: *mut c_void) -> u32;
    fn nv_rs_pci_read32(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_write32(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_os_sleep_us(microseconds: u32);
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
}

/// Refusal stages of log kind 1.
const STAGE_PARAM: u32 = 1;
const STAGE_BOARD: u32 = 2;
const STAGE_PMU: u32 = 3;
const STAGE_VBIOS: u32 = 4;
const STAGE_WATCH: u32 = 5;
const STAGE_POLL: u32 = 6;

/// The port watch before the first write: 20 bursts of 100 samples, 5 ms apart (about 0.1 s).
const WATCH_BURSTS: u32 = 20;
const WATCH_PER_BURST: u32 = 100;
const WATCH_GAP_US: u32 = 5_000;

/// BAR0 through the PCI adapter (each access takes the device's access mutex).
struct Bar0(*mut c_void);

impl RegisterIo for Bar0 {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let mut v = 0u32;
        if unsafe { nv_rs_pci_read32(self.0, u64::from(offset), &mut v) } != 0 {
            return Err(NvStatus::INVALID_LOCK_STATE);
        }
        Ok(v)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        if unsafe { nv_rs_pci_write32(self.0, u64::from(offset), value) } != 0 {
            return Err(NvStatus::INVALID_LOCK_STATE);
        }
        Ok(())
    }
}

fn log(pci: *mut c_void, kind: u32, v: [u32; 6]) {
    unsafe { nv_rs_gp100_pwr_log(pci, kind, v[0], v[1], v[2], v[3], v[4], v[5]) };
}

fn note(pci: *mut c_void, code: u32, value: u32) {
    unsafe { nv_rs_bringup_note(pci, code, value) };
}

fn refuse(pci: *mut c_void, stage: u32, v: [u32; 5]) -> Option<Gp100Power> {
    log(pci, 1, [stage, v[0], v[1], v[2], v[3], v[4]]);
    note(pci, note::RESULT, 0x1000 | stage << 8 | (v[0] & 0xff));
    None
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Probe,
    Poll,
    Off,
}

pub(crate) struct Gp100Power {
    pci: *mut c_void,
    mode: u32,
    layout: Layout,
    state: State,
    poller: Poller,
}

/// Reads the parameter and, when it asks for the sensor and everything fits, the layout.
/// `rtos` and `step`: the PMU plan parameters in force for this start.
///
/// # Safety
/// `pci` is the runtime's device token; process context.
#[inline(never)]
pub(crate) unsafe fn prepare(pci: *mut c_void, rtos: u32, step: u32) -> Option<Gp100Power> {
    let mode = unsafe { nv_rs_gp100_pwr_sensor() };
    if mode == ps::MODE_OFF {
        return None;
    }
    if mode > ps::MODE_POLL {
        return refuse(pci, STAGE_PARAM, [mode, 0, 0, 0, 0]);
    }
    let ids = unsafe { nv_rs_pci_ids(pci) };
    if ids != 0x10de_15f8 {
        return refuse(pci, STAGE_BOARD, [ids, 0, 0, 0, 0]);
    }
    // PMGR SETs give NVIDIA's firmware the sensors and their port; mode 3 asks PMGR for copy-outs;
    // `gp100_pmgr` sends the SETs and PMGR_LOAD with the plan.
    let pmgr = unsafe { nv_rs_gp100_pmgr() };
    if rtos == 3 || (rtos == 4 && (step & STEP_PMGR != 0 || pmgr != 0)) {
        return refuse(pci, STAGE_PMU, [rtos, step, pmgr, 0, 0]);
    }
    let mut bar0 = Bar0(pci);
    let mut rom = |off: u32| -> Option<u8> {
        if off >= 0x10_0000 {
            return None;
        }
        let w = bar0.read32(0x30_0000 + (off & !3)).ok()?;
        if w >> 20 == 0xbad {
            return None;
        }
        Some((w >> ((off & 3) * 8)) as u8)
    };
    let layout = match ps::parse_layout(&mut rom) {
        Ok(layout) => layout,
        Err(refusal) => return refuse(pci, STAGE_VBIOS, [refusal.code(), 0, 0, 0, 0]),
    };
    let [s0, s1] = layout.sensors;
    let input = |i: ps::Input| {
        u32::from(layout.sensors[usize::from(i.sensor)].addr) << 8 | u32::from(i.input)
    };
    let words = [
        u32::from(layout.port),
        u32::from(s0.addr) << 8 | u32::from(s1.addr),
        input(layout.board[0]) << 16 | input(layout.board[1]),
        u32::from(layout.board_offset_ma),
    ];
    log(pci, 0, [words[0], words[1], words[2], words[3], 0, 0]);
    note(pci, note::LAYOUT, words[0] << 16 | words[1]);
    Some(Gp100Power {
        pci,
        mode,
        layout,
        state: State::Probe,
        poller: Poller::default(),
    })
}

impl Gp100Power {
    /// One once-a-second wake: the watch and probe the first time, then a poll in mode 2.
    /// Returns the board power to publish. No lock may be held (the watch sleeps).
    #[inline(never)]
    pub(crate) fn tick(&mut self) -> Option<u32> {
        match self.state {
            State::Probe => {
                self.state = State::Off;
                self.probe()
            }
            State::Poll => {
                let mut bar0 = Bar0(self.pci);
                let mut delay = |us| unsafe { nv_rs_os_busy_us(us) };
                let result = ps::poll(&mut bar0, &self.layout, &mut delay);
                let mw = self.poller.book(result);
                if let Some(why) = self.poller.stopped {
                    self.state = State::Off;
                    log(self.pci, 7, [why, self.poller.good, self.poller.failed, 0, 0, 0]);
                }
                mw
            }
            State::Off => None,
        }
    }

    fn probe(&mut self) -> Option<u32> {
        let pci = self.pci;
        let port = self.layout.port;
        let mut bar0 = Bar0(pci);
        let watch = ps::watch(&mut bar0, port, WATCH_BURSTS, WATCH_PER_BURST, || unsafe {
            nv_rs_os_sleep_us(WATCH_GAP_US)
        })
        .unwrap_or_default();
        if !watch.quiet() {
            let v = [u32::from(port), watch.override_reg, watch.cntl, watch.samples, watch.active];
            refuse(pci, STAGE_WATCH, v);
            return None;
        }
        // Diagnostic read only: 0xd7a0 + 4 * port reads 0xcf for port 2 and 0xff for the other
        // ports in every stock trace; in the usual priv level mask layout bit 4 clear means the
        // host (level 0) may not write. Logged, not acted on.
        let plm = bar0.read32(0xd7a0 + 4 * u32::from(port)).unwrap_or(u32::MAX);
        log(pci, 2, [u32::from(port), watch.override_reg, watch.cntl, watch.samples, plm, 0]);
        let p = ps::probe(&mut bar0, &self.layout, &mut |us| unsafe { nv_rs_os_busy_us(us) });
        for (k, s) in p.sensors.iter().enumerate() {
            let addr = u32::from(self.layout.sensors[k].addr);
            let ids = u32::from(s.mfg) << 16 | u32::from(s.die);
            let error = s.error.map_or(0, ps::BusError::code);
            // The override register read back after our first write and after START.
            let (enable, start) = match s.error {
                Some(ps::BusError::NoControl { enable, start }) => (enable, start),
                _ => (0, 0),
            };
            log(pci, 3, [addr, ids, u32::from(s.config), error, enable, start]);
            note(pci, if k == 0 { note::ID0 } else { note::ID1 }, ids);
            if !s.identified() {
                continue;
            }
            for input in 0..3u8 {
                let q8 = self.layout.sensors[k].shunt_q8[usize::from(input)];
                if q8 == 0 {
                    continue;
                }
                let r = s.inputs[usize::from(input)];
                let board = self.layout.board.contains(&ps::Input { sensor: k as u8, input });
                let tag = u32::from(board) << 16 | addr << 8 | u32::from(input);
                let uv = r.shunt_uv() as u32;
                let v = [tag, u32::from(q8), r.bus_mv(), uv, r.current_ma(q8), r.power_mw(q8)];
                log(pci, 4, v);
            }
        }
        let configs = u32::from(p.sensors[0].config) << 16 | u32::from(p.sensors[1].config);
        note(pci, note::CONFIG, configs);
        let board_mw = p.board_mw.unwrap_or(0);
        note(pci, note::BOARD_MW, board_mw);
        log(pci, 5, [board_mw, self.mode, 0, 0, 0, 0]);
        if self.mode != ps::MODE_POLL {
            note(pci, note::RESULT, 1);
            return None;
        }
        if let Some(why) = ps::poll_refusal(&self.layout, &p) {
            let sensor = match why {
                ps::PollRefusal::NotIdentified(s) | ps::PollRefusal::Config(s) => usize::from(s),
                ps::PollRefusal::Implausible => usize::from(self.layout.board[1].sensor),
            };
            let s = &p.sensors[sensor];
            let value = match why {
                ps::PollRefusal::NotIdentified(_) => u32::from(s.die),
                ps::PollRefusal::Config(_) => u32::from(s.config),
                ps::PollRefusal::Implausible => board_mw,
            };
            let addr = u32::from(self.layout.sensors[sensor].addr);
            refuse(pci, STAGE_POLL, [why.code(), addr, value, 0, 0]);
            return None;
        }
        self.state = State::Poll;
        note(pci, note::RESULT, 0);
        log(pci, 6, [board_mw, 0, 0, 0, 0, 0]);
        p.board_mw
    }

    /// At teardown: the poll counts, and why polling stopped early (if it did).
    pub(crate) fn finish(&self) {
        if self.poller.good != 0 || self.poller.failed != 0 {
            note(self.pci, note::SAMPLES, self.poller.samples_word());
        }
        if let Some(why) = self.poller.stopped {
            note(self.pci, note::RESULT, 0x2000 | why);
        }
    }
}
