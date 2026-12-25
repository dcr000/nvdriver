//! GP100 PMU RTOS, stage 1 (opt-in module parameter `gp100_pmu_rtos`, default off): NVIDIA's
//! 580 HS ACR from gp100.fw runs on the PMU with a version-1 WPR that holds the 580 GPCCS, FECS
//! and PMU images, none lazy; when it halts the PMU is left light-secure with its boot loader,
//! and the host starts it as Nouveau gm20b_pmu_init does (no reset, argument block at the end
//! of DMEM, CPU start), here with the 580 argument layout and a surface for framebuffer queues.
//! The first message is read and classified. With `gp100_pmu_rtos=1` no command is ever sent;
//! with `=2` GPCCS and FECS are lazy in the WPR and, after the first message, the RTOS's ACR
//! unit is asked to register the WPR region and to bootstrap FECS and GPCCS (the requests of the
//! repo's GP107 580 PMU path, `gp107_pmu`), and nothing else. With `=3` (stage 2) mode 2 runs,
//! then, once graphics is up, read-only queries only (`Rtos::query_board`): VOLT rail voltage
//! reads and board-object group copy-outs with a surface scan. A watchdog compares the
//! voltage PWM with a snapshot taken before the ACR and stops the PMU and restores the PWM on
//! any change. Teardown stops the RTOS before the ACR unload. In every mode an always-on guard
//! (`gm200::guard`, gp100_guard.rs) watches the PWM and the PMU about every millisecond from the
//! CPU start until teardown resets the PMU; its latch fails every later check.
//!
//! With `=4` (stage 3) mode 2 runs, then, once graphics is up, the step `gp100_pmu_step` of
//! `gp100_replay`: NVIDIA's own requests before its first operating point, in its order, the
//! unexplained member bytes from a private per-card image (`nvidia-rs/gp100-replay-<bus>.bin`,
//! refused when absent). Steps 0..9 send no voltage or clock request; steps 10..12 then send
//! step 3.4's sub-steps (`gp100_operating_point`): the first operating point at today's
//! voltages with stock's first-point clocks, and in 12 one 6.25 mV step up and back, every point
//! checked against the hard limits first. Steps 13 and 14 (step 3.5a, 3.5c) are 11 with
//! read-only clock-area snapshots and a 4 s counter watch, and in 14 stock's point with the GPC
//! at 1037000 kHz and back, all at the read-back voltages. The guard window is one step above
//! the voltage at arm (12: the PWM duty may also rise one step) and a PMU halt is a full trip.
//!
//! Step 15 with the plan also follows the application clock limit (`nvidia-smi -ac`,
//! `gp100_app_clock`) from the hold tick: one checked plan move to the rung the limit allows and
//! back when it is lifted (`Rtos::follow_limit`).
//!
//! Child module of `gm200` (gm200_acr.rs). Notes 0x4c47_0360..0x4c47_03de and
//! 0x4c47_0450..0x4c47_045e (`note`).
use core::ffi::c_void;

use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    firmware_pack::Pack,
    firmware_unpack::Workspace,
    gp100_app_clock,
    gp100_idle::{self, Change, IdleWatch},
    gp100_guard::{self, Breach, Setting, Window},
    gp100_halt,
    gp100_held_low as held_low,
    gp100_ladder::{
        self as ladder, AfterStage2, Ctrl, CtrlRefused, HoldEnd, HoldSamples, Hub, HubRefused, Left,
        Outcome, Perf, Plan, PlanTop, Rung,
    },
    gp100_move_watch::{self as move_watch, AfterLeg, Leg, LegEnd, LimitLeg, Step, Then},
    gp100_operating_point::{self as point, Action, Limits, SubStep},
    gp100_plan_default::{self as plan_default, Choice, Settings},
    gp100_pmgr::Pmgr,
    gp100_power_cap,
    gp100_replay,
    gp100_thermal,
    gp100_util,
    gp100_rtos::{self, Framing, Pwm, PWM},
    gp100_way_back::{self, WayBack},
    gp107_acr::AcrFirmware,
    gp107_pmu_init::{SURFACE_BYTES, SURFACE_VA},
    pmu_fbq, pmu_irq_service, pmu_level, pmu_reply, pmu_volt,
    registers::RegisterIo,
    wpr_blob::{self, Composed, Gp100Inputs},
};

use super::super::{
    decode_firmware_record, gp100_file, nv_rs_bringup_note, nv_rs_os_busy_us,
    nv_rs_os_schedule_tick, nv_rs_rom_buffer_alloc, nv_rs_rom_buffer_free, start_falcon,
    validate_acr_dma, Aperture, ImageBuffer, LoadUcode, PreparedFirmware, ACR_CODE_BYTES, CODE_VA,
    PAGE, PMU, read_snapshot, wait_register, write_image,
};
use super::{
    bind_pmu_instance,
    guard::{Guard, Latch},
    reset_pmu,
};
use crate::{
    clock::LinuxClock,
    firmware_pack::{FirmwareBytes, LoadedPack},
    gpu::LockedGpuRegisters,
};

#[path = "gp100_pmgr.rs"]
mod pmgr;

#[path = "gp100_pmu_power_i2c.rs"]
mod power_i2c;

unsafe extern "C" {
    fn nv_rs_gp100_pmu_rtos() -> u32;
    fn nv_rs_gp100_limit_log(pci: *mut c_void, event: u32, a: u32, b: u32, c: u32);
    fn nv_rs_gp100_pmu_query() -> u32;
    fn nv_rs_gp100_pmu_step() -> u32;
    fn nv_rs_gp100_pmu_point() -> u32;
    fn nv_rs_gp100_pmu_hold_s() -> u32;
    fn nv_rs_gp100_pmu_idle_s() -> u32;
    fn nv_rs_gp100_idle_wake_alloc() -> u32;
    fn nv_rs_gp100_pwr_cap() -> u32;
    fn nv_rs_gp100_util() -> u32;
    fn nv_rs_gp100_thermal_c() -> u32;
    fn nv_rs_pci_read32(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_gp100_cap_log(pci: *mut c_void, kind: u32, a: u32, b: u32, c: u32);
    fn nv_rs_gp100_pmu_margin() -> u32;
    fn nv_rs_gp100_pmu_perf() -> u32;
    fn nv_rs_gp100_pmu_plan_top() -> u32;
    fn nv_rs_gp100_pmu_ladder() -> u32;
    fn nv_rs_gp100_pmu_sample() -> u32;
    fn nv_rs_gp100_pmu_curve() -> u32;
    fn nv_rs_gp100_pmu_ctrl() -> u32;
    fn nv_rs_gp100_pmu_hub() -> u32;
    fn nv_rs_gp100_pmu_guard_test() -> u32;
    fn nv_rs_gp100_pmu_guard_test_rail() -> u32;
    fn nv_rs_gp100_pmu_guard_idle_ms() -> u32;
    fn nv_rs_gp100_pmu_pwm_cap() -> u32;
    fn nv_rs_gp100_pmu_vid_floor() -> u32;
    fn nv_rs_copy_owned(destination: *mut c_void, source: *const c_void, bytes: usize);
    fn nv_rs_pci_bdf(
        pci: *mut c_void,
        domain: *mut u16,
        bus: *mut u8,
        dev: *mut u8,
        func: *mut u8,
    ) -> bool;
    fn nv_rs_pci_ids(pci: *mut c_void) -> u32;
}

/// Bring-up notes of the GP100 PMU RTOS path.
pub(crate) mod note {
    /// Highest phase reached: 1 firmware composed, 2 armed (PWM snapshot, cap, no-op write, surface
    /// cleared), 3 HS ACR halted with MAILBOX0 0 and WPR1 as requested, 4 PMU light-secure and
    /// halted after the ACR, 5 instance bound, 6 argument block written, 7 BOOTVEC set and CPU
    /// started, 8 FBQ INIT with status 0, 9 two-second watch clean, 10 no-op write after the boot
    /// held, 11 FECS/GPCCS and the context self-test passed with the RTOS running, 12 RTOS
    /// stopped at teardown, 13 PWM equal to the snapshot after the ACR unload, 14 (mode 3, between
    /// 11 and 12) stage 2 queries done, 15 (mode 4) the stage 3 step completed with every reply OK.
    pub const PHASE: u32 = 0x4c47_0360;
    /// On failure: the phase that failed, then the errno.
    pub const FAILED_PHASE: u32 = 0x4c47_0361;
    pub const ERROR: u32 = 0x4c47_0362;
    /// Firmware preparation step that failed (see `prepare`), then the errno.
    pub const PREPARE_STEP: u32 = 0x4c47_0363;
    pub const PREPARE_ERROR: u32 = 0x4c47_0364;
    /// ACR header, ten notes before the descriptor gate (`note_acr_header`): non-secure code
    /// offset, size; data offset, size; secure code offset, size; patch location; descriptor
    /// offset; patch location minus data offset; version-1 descriptor bytes (0x278). The gate
    /// (prepare step 10) wants the descriptor inside the data section and the 16-byte signature
    /// inside it too, past the descriptor.
    pub const ACR_HEADER: u32 = 0x4c47_0365;
    /// Composed WPR image bytes, then the number of clients.
    pub const WPR_TOTAL: u32 = 0x4c47_0366;
    /// PWM snapshot before the ACR: four notes, 0x20340, 0x20344, 0x20348, 0x2034c.
    pub const PWM_SNAPSHOT: u32 = 0x4c47_0367;
    /// The 0x2034c duty cap in force for this card (after the VID line notes since stage 3.7):
    /// the table or `gp100_pmu_pwm_cap`, or the plan's window (`gp100_pmu_perf`), never past
    /// the card's outer limit (`gp100_ladder::outer_limit_uv`).
    pub const DUTY_CAP: u32 = 0x4c47_0368;
    /// No-op write proof before the ACR / after the RTOS boot: mask of registers whose readback
    /// differed (bit n = PWM[n]); 0x100 = refused, the duty is above the cap.
    pub const NOOP_BEFORE: u32 = 0x4c47_0369;
    pub const NOOP_AFTER: u32 = 0x4c47_036a;
    /// PMU SCTL and CPUCTL after the HS ACR halted.
    pub const SCTL_AFTER_ACR: u32 = 0x4c47_036b;
    pub const CPUCTL_AFTER_ACR: u32 = 0x4c47_036c;
    /// PMU instance register 0x10a480 after the ACR.
    pub const INSTANCE_AFTER_ACR: u32 = 0x4c47_036d;
    /// Bind action: bit 0 rebound (0x480 differed), bit 1 transfer indices rewritten.
    pub const BIND_ACTION: u32 = 0x4c47_036e;
    /// BOOTVEC as the ACR left it, then the value written (the PMU layout's bootloader offset).
    pub const BOOTVEC_BEFORE: u32 = 0x4c47_036f;
    pub const BOOTVEC_WRITTEN: u32 = 0x4c47_0370;
    /// PMU clock for the argument block: raw 0x137190, then the decoded kHz (0 = undecodable).
    pub const CLOCK: u32 = 0x4c47_0371;
    /// DMEM offset of the argument block, then the words whose readback differed (0xffffffff
    /// when DMEM did not read back at all).
    pub const ARGUMENTS: u32 = 0x4c47_0372;
    pub const ARGUMENT_READBACK: u32 = 0x4c47_0373;
    /// After the watch: PMU CPUCTL, MAILBOX0, MAILBOX1, IRQSTAT.
    pub const AFTER_START: u32 = 0x4c47_0374;
    /// First-message framing: 1 FBQ, 2 DMEM queues, 3 none within 2 s, 4 unknown.
    pub const FRAMING: u32 = 0x4c47_0375;
    /// Message queue head (0x10a4c8), then tail (0x10a4cc), when the framing was decided.
    pub const QUEUE: u32 = 0x4c47_0376;
    /// FBQ INIT: firmware status | falcon value << 16, then memory offset << 16 | bytes.
    pub const INIT: u32 = 0x4c47_0377;
    pub const INIT_MEMORY: u32 = 0x4c47_0378;
    /// Dump words in order: the 0x40-byte message (surface slot or DMEM at the tail), then for
    /// FBQ the two 16-byte build fields.
    pub const DUMP: u32 = 0x4c47_0379;
    /// Milliseconds from the CPU start to the first message (0xffffffff: none).
    pub const INIT_MS: u32 = 0x4c47_037a;
    /// Watch: PWM checks made, then the longest gap between two checks in microseconds.
    pub const WATCH: u32 = 0x4c47_037b;
    /// In-line watchdog trip: phase << 8 | trip code (`gp100_guard::code`: 1 period 0x20340,
    /// 3 period 0x20348, 2 0x20344 changed, 4 duty rose, 5 duty above the cap, 6 a VID line's
    /// OE/OUT_NEG/MODE/SPECIAL_IDX changed, 7 GPIO-VID code below the floor), then the watched
    /// words read in window order: 0x20340, 0x20348, 0x20344, 0x2034c, then the VID lines
    /// 0xd610, 0xd614, 0xd618, 0xd628, 0xd62c, 0xd638, 0xd67c.
    pub const TRIP: u32 = 0x4c47_037c;
    /// Rails restore (`gp100_guard::restore`, both regulators): 1 written, read back equal and
    /// the VID pins following, 2 not (see `RESTORE_DETAIL`).
    pub const RESTORE: u32 = 0x4c47_037d;
    /// Teardown: PMU CPUCTL before the stop, then 1 once the PMU is reset.
    pub const STOP: u32 = 0x4c47_037e;
    /// End: 1 both regulators equal the snapshot after the ACR unload (PWM words, VID line
    /// registers and pins), 0 not (a restore follows), 2 left where they are (a walk down that
    /// did not reach rung 0), 3 at the kept setting (`gp100_way_back`: after a trip or a failed
    /// start a clock above the first point's may still run).
    pub const END_PWM: u32 = 0x4c47_037f;
    /// The `gp100_pmu_rtos` mode at preparation: 1 no command (GPCCS/FECS not lazy), 2 GPCCS/FECS
    /// lazy and bootstrapped by the RTOS.
    pub const MODE: u32 = 0x4c47_0380;
    /// Mode 2, each request's outcome (`Rtos::bootstrap_graphics`): the firmware status (0 = OK),
    /// or 0x1_0000 | status when the transport refused or failed. First the INIT taken by the
    /// transport, then the WPR region request (region 1, offset 0), then the bootstrap of FECS,
    /// then that of GPCCS (`BOOTSTRAP` twice).
    pub const TRANSPORT_INIT: u32 = 0x4c47_0381;
    pub const REGION: u32 = 0x4c47_0382;
    pub const BOOTSTRAP: u32 = 0x4c47_0383;
    /// Mode 2, after the bootstrap: FECS SCTL (0x409240), then GPCCS SCTL (0x41a240); NVIDIA's
    /// driver runs them light-secure (0x7021).
    pub const GRAPHICS_SCTL: u32 = 0x4c47_0384;
    /// Mode 2, an event message seen during a request: unit << 8 | type.
    pub const EVENT: u32 = 0x4c47_0385;
    /// `gp100_pmgr`: each PMGR request's answer, stock index << 24 | status (0 OK; 0x1_0000 |
    /// status the transport refused or failed, 0x2_0000 the transport stopped, 0x3_0000 | code
    /// not built from the image; #138/#167 are THERM fn 2, `gp100_pmgr` bit 1); then the first
    /// board power reading (mW, channel 0 as read).
    pub const PMGR: u32 = 0x4c47_0450;
    pub const PMGR_READING: u32 = 0x4c47_0451;
    /// `gp100_pmgr`, 7 values, read only: the moment (1 before the first SET, 2 before
    /// PMGR_LOAD, 3 when a check first sees the guard latched after PMGR requests went out),
    /// then the power monitors' I2C port words as `gp100_halt::PORT` (CNTL 0xd040, override
    /// 0xd054, 0xd7a8, 0xd7d0, 0xd794, 0xd798).
    pub const PMGR_PORT: u32 = 0x4c47_0452;
    /// `gp100_pmgr`: the bring-up's early status GET (`Rtos::pmgr_first_read`) not answered 0:
    /// its status (as `PMGR`), or the error code (negative) when it failed. PMGR goes on;
    /// the tick reads.
    pub const PMGR_FIRST_REFUSED: u32 = 0x4c47_0457;
    /// `gp100_pwr_cap`, every governor decision (`gp100_power_cap::Decision`), 5 values: kind
    /// (1 down, 2 up, 3 released, 4 held at the floor, 5 reading lost), the mean of the
    /// window (mW; 0 when not known), the cap (mW; 0 cleared), the rung from (held, or
    /// `0xffffffff`), the rung to (the new ceiling; `0xffffffff` released or none).
    pub const POWER_CAP: u32 = 0x4c47_0455;
    /// `gp100_util`: 9 values, the first 10 seconds and then once a minute: utilization.gpu
    /// (percent; 0xffffffff when the reference did not count), then the second's deltas of
    /// the PMU idle counters 2, 1, 3, 4, 5, 6, 7 (`gp100_util::COUNTERS`), then the seconds read.
    /// Once with the value 0xfffffffe, then `gp100_util::setup_note`: how many of the 15
    /// counter writes (`PMU_IDLE`) went through, whether the reference control was written,
    /// and what it read before.
    pub const UTIL: u32 = 0x4c47_0456;
    /// In the halt dump: the same port words, read by the guard before its trip.
    pub const HALT_PORT: u32 = 0x4c47_0453;
    /// `gp100_pmu_step` bit 9 (`EXTRA_IDLE`): the moment (1 right before #15, 2 right after
    /// its answer), then how many of the 15 idle counter writes (`PMU_IDLE`) the lock took.
    pub const PMU_IDLE: u32 = 0x4c47_0454;
    /// Mode 3 (stage 2), `Rtos::query_board`. Per VOLT_RAIL_GET_VOLTAGE (rail 0, then rail 1):
    /// the rail, the status (firmware status; 0x1_0000 | status when the transport refused),
    /// then reply words +0x10 (microvolts) and +0x14.
    pub const VOLTAGE: u32 = 0x4c47_0386;
    /// Words the PMU wrote into the surface before the probe (non-zero outside the queues and
    /// 0x10600..0x10644; the surface was zeroed before the RTOS start): the number of ranges,
    /// the bytes, then up to 8 (offset, bytes) pairs. These ranges are left alone. More than
    /// 8 ranges skips the layout probe.
    pub const BOOT_AREAS: u32 = 0x4c47_0387;
    /// Pattern fill: words written, then milliseconds.
    pub const FILL: u32 = 0x4c47_0388;
    /// Per copy-out: unit << 8 | class, then its status (as `VOLTAGE`), then the changed ranges
    /// found by the scan, the changed bytes, then up to 4 (offset, bytes) pairs in
    /// `GROUP_RANGE`, then the scan's milliseconds in `SCAN_MS`.
    pub const GROUP: u32 = 0x4c47_0389;
    pub const GROUP_STATUS: u32 = 0x4c47_038a;
    pub const GROUP_CHANGED: u32 = 0x4c47_038b;
    pub const GROUP_RANGE: u32 = 0x4c47_038c;
    pub const SCAN_MS: u32 = 0x4c47_038d;
    /// End of the queries: requests sent, firmware refusals (non-zero status), then 1 when the
    /// queries stopped early (transport timeout or refusal; the rest were not sent), else 0.
    pub const QUERY_SUMMARY: u32 = 0x4c47_038e;
    /// Stage 2b: the `gp100_pmu_query` value, then the plan length (0xffffffff: value not
    /// known, nothing sent). See `gp100_rtos::query_plan`.
    pub const QUERY_SELECT: u32 = 0x4c47_038f;
    /// After a timeout or transport refusal: the queue positions read just before the request
    /// and again after it, six each: HPQ head 0x10a4a0, HPQ tail 0x10a4b0, LPQ head 0x10a4a4,
    /// LPQ tail 0x10a4b4 (the request goes on the LPQ), MSGQ head 0x10a4c8, MSGQ tail
    /// 0x10a4cc.
    pub const QUEUES_BEFORE: u32 = 0x4c47_0390;
    pub const QUEUES_AFTER: u32 = 0x4c47_0391;
    /// Then the PMU falcon: CPUCTL 0x10a100, SCTL 0x10a240, MAILBOX0 0x10a040, MAILBOX1
    /// 0x10a044, IRQSTAT 0x10a008, IRQMASK 0x10a018, IRQDEST 0x10a01c.
    pub const FALCON: u32 = 0x4c47_0392;
    /// Then the PC trace as Nouveau gm200_flcn_tracepc reads it: TIDX (0x10a148), then up to 8
    /// TRACEPC entries (index written to 0x10a148, PC read from 0x10a14c).
    pub const TRACE: u32 = 0x4c47_0393;
    /// Then the transport's counters: messages it rejected (left in the queue), messages with
    /// an unexpected number or checksum, events taken, and 1 if it is now failed.
    pub const TRANSPORT: u32 = 0x4c47_0394;
    /// Then, when the message queue is not empty, the 16 words of the element at its tail.
    pub const MSGQ_PEEK: u32 = 0x4c47_0395;
    /// Then the verdict (`gp100_rtos::Verdict`): 1 consumed and ignored, 2 never read, 3 a
    /// message left in the queue, 4 halted.
    pub const VERDICT: u32 = 0x4c47_0396;
    /// Before each query: its number as in `gp100_pmu_query` (1..13 a copy-out, 14 rail 0,
    /// 15 rail 1).
    pub const QUERY: u32 = 0x4c47_0397;
    /// The always-on guard (`gm200::guard`), when it starts right after the RTOS CPU start:
    /// the requested period in ns (1000000), the number of watched registers (11: 4 PWM words
    /// and 7 VID lines), the trip test delay in ms (`gp100_pmu_guard_test`; 0 off, 0xffffffff
    /// asked but not armed), then the test rail (`gp100_pmu_guard_test_rail`: 0 PWM, 1 VID).
    pub const GUARD_START: u32 = 0x4c47_0398;
    /// When the guard is retired (teardown, rollback or an in-line trip), after the timer was
    /// joined: passes made, the longest gap between two passes in microseconds, the
    /// milliseconds from the start to the last pass.
    pub const GUARD_PASSES: u32 = 0x4c47_0399;
    /// Then, after a guard trip: test << 16 | watched index << 8 | trip code (codes as
    /// `TRIP`, plus 0x20 a halt handled as a trip; test 1 when the trip-test window was in
    /// force), the pass number, the PMU CPUCTL at detection, then the 11 watched words read
    /// (order as `TRIP`).
    pub const GUARD_TRIP: u32 = 0x4c47_039a;
    /// Then: 1 if NV_PMC_ENABLE read back with the PMU bit clear after the stop, then the
    /// restore as `RESTORE_DETAIL` (its first four words), then ns from detection to the PMU
    /// stopped, ns from detection to both regulators written back and verified, then the
    /// setting put back (`RESTORE_DETAIL`'s fifth word).
    pub const GUARD_RESTORE: u32 = 0x4c47_039b;
    /// Then, after the PMU was found halted (CPUCTL bit 4) outside a planned reset: CPUCTL, the
    /// pass number, milliseconds from the guard start.
    pub const GUARD_HALT: u32 = 0x4c47_039c;
    /// Then, after a guard register read failed (device removed): the errno, the pass number.
    pub const GUARD_LOST: u32 = 0x4c47_039d;
    /// When a check first sees the guard latched (or teardown finds a latch no check saw, phase
    /// 12): the latch bits (1 tripped, 2 halted, 4 lost), then the phase. After a trip, both
    /// regulators are then restored once more from process context (`RESTORE`).
    pub const GUARD_LATCH: u32 = 0x4c47_039e;
    /// Last guard note: the final state bits, then 0 (timer closed) or the close errno (timer,
    /// its lease and data leaked).
    pub const GUARD_END: u32 = 0x4c47_039f;
    /// Guard pace (`gp100_pmu_guard_idle_ms`), when the guard is retired with the parameter
    /// set, right after `GUARD_PASSES` (whose gap then counts fast passes only): passes that
    /// followed a slow re-arm, the longest gap before such a pass in microseconds, the times
    /// the pace went slow, the parameter (ms).
    pub const GUARD_PACE: u32 = 0x4c47_0480;
    /// The pace may go slow: the card arrived at the plan's idle point (rung 0) through a
    /// verified idle move. The parameter (ms), then the guard's pass count.
    pub const GUARD_SLOW: u32 = 0x4c47_0481;
    /// The pace went back to 1 ms before a request: microseconds the hand-shake took, then the
    /// passes completed meanwhile (at least 2).
    pub const GUARD_FAST: u32 = 0x4c47_0482;
    /// The hand-shake failed and the request was not sent: 1 timeout, 2 the guard latched, 3
    /// the timer refused the re-arm (closing); then microseconds waited, then passes seen.
    pub const GUARD_PACE_FAILED: u32 = 0x4c47_0483;
    /// The regulators were not at a move's voltages `gp100_way_back::RAILS_MS` after the
    /// voltage request answered 0, so its clock request was not sent: the targets, then the
    /// regulators as the host reads them (rail 0, rail 1; µV).
    pub const RAILS_LATE: u32 = 0x4c47_0487;
    /// `gp100_pmu_curve`, before the `REPLAY_READBACK` pair of #42: the byte offset in the
    /// member region of the next `CURVE_WORD`, where it does not follow the last one.
    pub const CURVE_AT: u32 = 0x4c47_0488;
    /// A non-zero word of the curve read-back; the next one is 4 bytes further.
    pub const CURVE_WORD: u32 = 0x4c47_0489;
    /// At arm, with the PWM snapshot: the seven VID line registers (0xd610, 0xd614, 0xd618,
    /// 0xd628, 0xd62c, 0xd638, 0xd67c), then the GPIO-VID code (0xffffffff: a line not driven).
    pub const VID_SNAPSHOT: u32 = 0x4c47_03a0;
    /// The GPIO-VID code floor in force (snapshot code - 3, or `gp100_pmu_vid_floor`, or the
    /// plan's window; never below 32 = 1.0 V nor past the card's outer limit), then the
    /// parameter.
    pub const VID_FLOOR: u32 = 0x4c47_03a1;
    /// The snapshot is outside the window (`gp100_guard::Refusal`: 1 PWM duty above the cap,
    /// 2 a VID line not a driven output, 3 code below the floor); the bring-up fails at phase 2.
    pub const RAILS_REFUSED: u32 = 0x4c47_03a2;
    /// After `RESTORE`: 1 if the GPIO-VID regulator was written first (its voltage had to come
    /// down), the mask of failed writes (bit n = write n of the plan), the verify mask (bit n =
    /// watched register n not back, order as `TRIP`; 0xffffffff unreadable), then pins:
    /// mismatch mask before any trigger (bit n = VIDn) | 0x100 if the PGPIO update trigger
    /// (0xd604) was written | mismatch mask after it << 16, then the setting put back (PWM duty
    /// << 16 | GPIO-VID code).
    pub const RESTORE_DETAIL: u32 = 0x4c47_03a3;
    /// Mode 4: the `gp100_pmu_step` value, then the number of requests it sends (0xffffffff: a
    /// value that sends none).
    pub const REPLAY_STEP: u32 = 0x4c47_03a4;
    /// Mode 4, at preparation: the image request result (0 loaded, -2 not installed, other
    /// errno), then its size; at the step: the image check (0 good, else
    /// `gp100_replay::ImageError`).
    pub const REPLAY_IMAGE: u32 = 0x4c47_03a5;
    /// Mode 4, at arm: the tightened PWM duty cap, then the tightened GPIO-VID code floor.
    pub const REPLAY_TIGHT: u32 = 0x4c47_03a6;
    /// Before each request: stock index << 16 | unit << 8 | function.
    pub const REPLAY_REQUEST: u32 = 0x4c47_03a7;
    /// The member written before the request: surface offset, then CRC32 of the whole region
    /// (the decoder's member `crc32`).
    pub const REPLAY_MEMBER_CRC: u32 = 0x4c47_03a8;
    /// CRC32 of the request body (bytes 0x10 up to the RPC size; the decoder's `body-crc32`).
    pub const REPLAY_BODY_CRC: u32 = 0x4c47_03a9;
    /// The reply: firmware status (0 good), or 0x1_0000 | status for a transport refusal.
    pub const REPLAY_STATUS: u32 = 0x4c47_03aa;
    /// Reply values: #21/#22 the rail voltage in µV; #41 the six evaluated limits in µV.
    pub const REPLAY_VALUE: u32 = 0x4c47_03ab;
    /// At the end: requests sent, the stock index of the last one, 1 if the step completed.
    pub const REPLAY_SUMMARY: u32 = 0x4c47_03ac;
    /// The step was not started or stopped before a request: reason (1 transport not ready,
    /// 2 no image, 3 image refused, 4 request not buildable, 5 the card is not one the ladders
    /// were made for: 1 board, 2 address, 3 no evaluation, 4 a shared word, 5 a rail limit),
    /// then the detail.
    pub const REPLAY_REFUSED: u32 = 0x4c47_03ad;
    /// After a copy-out (#39, #42): CRC32 of the whole member region, then its non-zero words.
    pub const REPLAY_READBACK: u32 = 0x4c47_03ae;
    /// Halt evidence (`gp100_halt`, register list and public sources there), read before
    /// anything disables the PMU. First the source (1: the guard, in the pass that found CPUCTL
    /// halted, before its trip; 2: the timeout diagnosis, PMU still enabled), then the
    /// microseconds the reads took (0 for the diagnosis). Then one code per group, words in
    /// `gp100_halt::range` order; 0xffffffff is a word not read (condition not met, or the read
    /// failed).
    pub const HALT_DUMP: u32 = 0x4c47_03af;
    /// CPUCTL, MAILBOX0, MAILBOX1, IRQSTAT, IRQMASK, IRQDEST, OS, IDLESTATE, DEBUG1, DEBUGINFO,
    /// SCTL (PMU + 0x100, 0x040, 0x044, 0x008, 0x018, 0x01c, 0x080, 0x04c, 0x090, 0x094,
    /// 0x240).
    pub const HALT_FALCON: u32 = 0x4c47_03b0;
    /// EXTERRSTAT 0x16c, EXTERRADDR 0x168 (when EXTERRSTAT bit 31), the PMU BAR0 master error
    /// status 0x7b0, its address, data, timeout, control 0x7a0..0x7ac (when the status is
    /// non-zero), FECS error 0x988, host error 0x990.
    pub const HALT_ERROR: u32 = 0x4c47_03b1;
    /// HPQ head, HPQ tail, LPQ head, LPQ tail, MSGQ head, MSGQ tail.
    pub const HALT_QUEUES: u32 = 0x4c47_03b2;
    /// PMU mailboxes 0..11 (PMU + 0x450 + 4 x i; nvgpu: mailbox 6 = 0xdeaddead is a mode
    /// mismatch).
    pub const HALT_MAILBOX: u32 = 0x4c47_03b3;
    /// PMU debug 0..3 (PMU + 0x5c0 + 4 x i).
    pub const HALT_DEBUG: u32 = 0x4c47_03b4;
    /// ICD reads (halted falcon only): PC, SP, EXCI, CSW, CTX, IMB, DMB.
    pub const HALT_ICD: u32 = 0x4c47_03b5;
    /// TRACEIDX, then eight TRACEPC entries (most recent branch first).
    pub const HALT_TRACE: u32 = 0x4c47_03b6;
    /// In the diagnosis after a trip: the 16 words of the MSGQ element at the tail the guard
    /// read before the trip, when its MSGQ was not empty (the live registers read 0xbadf1201
    /// by then; the surface is in VRAM and still readable).
    pub const HALT_MSGQ: u32 = 0x4c47_03b7;
    /// Mode 4, before the first request: the 32 GPIO line registers 0xd610 + 4 x line, read
    /// only (stock's host sets lines 3, 4, 9, 11, 12 to 0x5000 and line 28 to 0x2057 before
    /// its RTOS start; #16's pin table names the same lines).
    pub const REPLAY_GPIO: u32 = 0x4c47_03b8;
    /// Step 3.4 (steps 10..12), at arm: the PWM duty steps allowed above the snapshot (12: 1).
    /// After step 9's requests: the sub-step (1 a, 2 b, 3 c), its action count, then the
    /// highest voltage the window allows on rail 0 (GPIO-VID) and rail 1 (PWM), then stock's
    /// first-point voltage on this card for rail 0 and rail 1 (the lowest target allowed), µV.
    pub const POINT_STEP: u32 = 0x4c47_03b9;
    /// Per domain (0x1000, 0x4000, 0x2000, 0x8000): the domain, the samples taken, the kHz the
    /// counter reported (0: none within `SAMPLE_TRIES`). Each sample's request, body CRC and
    /// status are noted as `REPLAY_*` on the first try only (stock index 154).
    pub const POINT_SAMPLE: u32 = 0x4c47_03ba;
    /// Per rail read: the firmware's rail 0 and rail 1 (VOLT_RAIL_GET_VOLTAGE, stock 21 and 22
    /// in `REPLAY_REQUEST`), then the host's reading of the GPIO-VID code and the PWM duty as
    /// µV, then the value all four should be.
    pub const POINT_RAILS: u32 = 0x4c47_03bb;
    /// Before a point, once it passed the hard limits: rail 0 target, floor, rail 1 target,
    /// floor (µV), then the direction (0 up, 1 down). The three requests follow as
    /// `REPLAY_REQUEST` (stock 129, 130, 131 up; 159, 160, 161 down), `REPLAY_BODY_CRC`,
    /// `REPLAY_STATUS`.
    pub const POINT_TARGET: u32 = 0x4c47_03bc;
    /// A point refused by the hard limits (`gp100_operating_point::Refused::code`: reason << 8
    /// | rail or domain), then the action index. Nothing of that point was sent.
    pub const POINT_REFUSED: u32 = 0x4c47_03bd;
    /// After each action: action index << 8 | 1 when it went as expected (0 otherwise).
    pub const POINT_ACTION: u32 = 0x4c47_03be;
    /// At the end: requests sent, actions done, 1 if the sub-step completed as expected.
    pub const POINT_SUMMARY: u32 = 0x4c47_03bf;
    /// After each point's dwell (information only): per counter of
    /// `gp100_operating_point::RESAMPLED` (0x1000, then 0x8000), the domain, then the kHz it
    /// reports. The sample's request, body CRC and status are noted as `REPLAY_*` (stock 154).
    pub const POINT_RESAMPLE: u32 = 0x4c47_03c0;
    /// Step 3.5's watch after a point (information only): per `RESAMPLED` counter, at its first
    /// sample and at every change of value, the domain, the ms since the point's last request
    /// was answered, then the kHz. Samples are not noted as `REPLAY_*` unless a status is not 0.
    pub const POINT_WATCH: u32 = 0x4c47_03c1;
    /// At the end of each watch, per `RESAMPLED` counter: the domain, the ms since the point,
    /// the kHz of the last sample, then the samples taken.
    pub const POINT_WATCH_END: u32 = 0x4c47_03c2;
    /// Step 3.5's read-only clock-area snapshot: the moment (1 before #128, then 2, 3, ... at
    /// each snapshot after it), the 22 values in `gp100_operating_point::CLOCK_SNAPSHOT` order,
    /// then the mask of those that differ from stock's (bit n = value n).
    pub const POINT_SNAPSHOT: u32 = 0x4c47_03c3;
    /// Stage 3.6 (step 15), after step 10's actions: the rung asked for (`gp100_pmu_point`, or
    /// the plan's top rung), the ladder's length, the guard window's voltage on rail 0 and rail
    /// 1 (µV), the hold limit (s; u32::MAX: until teardown), then 0 when every move of the climb
    /// and the way back passed the hard limits (`gp100_ladder::check_plan`, for the plan
    /// `check_jump_plan`; otherwise its refusal code, and nothing is sent), then the margin
    /// added to every target (`gp100_pmu_margin` or the plan's, µV).
    pub const LADDER_PLAN: u32 = 0x4c47_03c4;
    /// Before each move: rung << 8 | 1 going down (0 up), rail 0 and rail 1 target (µV; floor
    /// equal), the GPC clock (kHz), the order (0 voltage first, 1 clocks first). Then
    /// `POINT_TARGET`, the requests as `REPLAY_REQUEST` etc. (voltage first: 129, 131, 130 then
    /// `RUNG_ARRIVAL`; clocks first: 159, 161, `RUNG_ARRIVAL`, 160), then `POINT_RAILS`.
    pub const RUNG: u32 = 0x4c47_03c5;
    /// After each move's clock request (before the voltage request when the clocks go first):
    /// the rung, the ms from the clock request's answer to the counter's arrival (u32::MAX: it
    /// did not arrive within `ARRIVAL_MS`, and a voltage request after it is not sent), the
    /// last 0x1000 kHz, the samples, the lowest and the highest sample within 1 % of the rung's
    /// clock (0, 0: none). `RUNG_WATCH` follows when it did not arrive.
    pub const RUNG_ARRIVAL: u32 = 0x4c47_03c6;
    /// A move refused by the hard limits (`gp100_ladder::Refused::code`), then the rung.
    pub const RUNG_REFUSED: u32 = 0x4c47_03c7;
    /// After the climb: the rung asked for (the plan: its highest stage), the highest rung
    /// reached (u32::MAX: none; a stage held low was not reached: the value stays rung 0), the
    /// rung the card is at now, requests sent, 1 if it reached the rung asked for (the plan: 1
    /// if a stage is held, `PLAN_STAGE` says which).
    pub const LADDER_SUMMARY: u32 = 0x4c47_03c8;
    /// The hold starts: the rung, the hold limit (s).
    pub const HOLD: u32 = 0x4c47_03c9;
    /// The hold ends: the reason (`gp100_ladder::HoldEnd`), the rung held, ms held (from the
    /// hold's start to the end of the way down, so it includes the way down), the rung after the
    /// walk down (u32::MAX: not known), 1 if the walk down reached rung 0.
    pub const HOLD_END: u32 = 0x4c47_03ca;
    /// Stage 3.7 (`gp100_pmu_perf`), right after `LADDER_PLAN` (alone when the card has no
    /// plan or a value is refused), 12 values: the parameter, 0 when the plan can run
    /// (otherwise a `gp100_ladder::Refused` code, and nothing is sent), stage 1's rung and GPC
    /// clock (kHz), stage 2's rung and GPC clock (u32::MAX and 0: none), `gp100_pmu_plan_top`,
    /// the margin (µV), the guard window's voltage on rail 0 and rail 1 (µV, computed from the
    /// highest stage's targets), the card's outer limit (µV), then the hold limit (s; u32::MAX:
    /// until teardown).
    pub const PERF_PLAN: u32 = 0x4c47_03cb;
    /// Stage 3.8, after the plan's climb (before `LADDER_SUMMARY`): the stage held (0 none: the
    /// failure path follows; 1 stage 1; 2 stage 2), the rung the card is at (u32::MAX: none),
    /// why stage 2 was left (`gp100_ladder::Left`: 0 not left or not tried, 1 did not arrive,
    /// 2 rails or the voltage request not as expected, 3 refused unsent, 5 not tried: stage 1
    /// is held low, after `STAGE_HELD_LOW`), then 1 if the move back to stage 1 arrived with
    /// its rails.
    pub const PLAN_STAGE: u32 = 0x4c47_03cc;
    /// Hold sampling (`gp100_pmu_sample`), at the end of every hold before the way down (and at
    /// a guard trip), 24 values: the parameter, samples started, samples failed, 1 if sampling
    /// stopped (the transport failed), the held GPC clock (kHz), the 0x1000 counter's count,
    /// lowest, highest and last (kHz), rail 0's then rail 1's sensed voltage from the firmware
    /// (count, lowest, highest, last; µV), rail 0's then rail 1's voltage from the host's VID
    /// and PWM registers (lowest, highest; µV), ms into the hold of the first sample more than
    /// 0.2 % under the held clock (u32::MAX: none), the longest and the total time of a
    /// sample (µs, under the node lock).
    pub const HOLD_SAMPLES: u32 = 0x4c47_03cd;
    /// The first sample more than 0.2 % under the held clock: ms into the hold, the counter
    /// (kHz), the held clock (kHz), rail 0 and rail 1 as the firmware senses them (µV; 0: not
    /// read).
    pub const SAMPLE_LOW: u32 = 0x4c47_03ce;
    /// Controllers-on test mode (`gp100_pmu_ctrl`), right after `HOLD` when asked for, 6
    /// values: the parameter, 0 when the controllers were switched on (otherwise a
    /// `gp100_ladder::CtrlRefused` code, and nothing is sent; 5: the stage is held low,
    /// `STAGE_HELD_LOW`), the status of stock's #134 (a2 x4) and #136 (a2 x0) (u32::MAX: not
    /// sent), the guard window's PWM duty cap and GPIO-VID code floor. When #134 or #136
    /// failed, `CTRL_OFF` follows (switched off again at once).
    pub const CTRL_ON: u32 = 0x4c47_03cf;
    /// The controllers switched off (before the way down, or at once after a failed start), 8
    /// values: the status of stock's #128 (a0 x4) and #166 (a0 x0) (u32::MAX: not sent), 1 if
    /// both regulators were back at the held targets within `CTRL_SETTLE_MS`, the ms waited,
    /// the regulators read by the host at the end (rail 0, rail 1; µV), the held targets (µV).
    /// Not back: the way down still goes (clocks first, then the voltage request, which sets
    /// rung 0's targets whatever the regulators were left at).
    pub const CTRL_OFF: u32 = 0x4c47_03d0;
    /// Controllers on, a regulator below its held target on two reads in a row (the hold tick,
    /// at least once a second): the regulator, the second read (µV), the target (µV), ms into
    /// the hold. A trip follows (the PMU stopped, both regulators back to the held targets).
    pub const CTRL_LOW: u32 = 0x4c47_03d1;
    /// Hold sampling, all four clock domains (information only; nothing is decided from
    /// them), at the end of the hold right after `HOLD_SAMPLES`, 21 values: per domain in
    /// `DOMAINS` order (0x1000, 0x4000, 0x2000, 0x8000) the held point's kHz, samples, lowest,
    /// highest, last (kHz); then the failed reads of the other three. 0x1000 is read every
    /// sample (2 s); the other three all in the first sample, then one per sample in turn
    /// (each about every 6 s).
    pub const HOLD_DOMAINS: u32 = 0x4c47_03d2;
    /// The same 21 values once, right after the first sample (the first full round).
    pub const DOMAINS_FIRST: u32 = 0x4c47_03d3;
    /// The host clock divider (`gp100_pmu_hub`, `gp100_ladder::HUB_REGISTER`) on the way up,
    /// right after the plan's first point arrived, 4 values: the word read (u32::MAX: the read
    /// failed), the word written (0: none), the word read back (0: none), 0 when raised to
    /// `HUB_P0` (otherwise a `gp100_ladder::HubRefused` code; 5: `gp100_pmu_hub` refused). After
    /// a bad read back `HUB_OFF` follows at once.
    pub const HUB_ON: u32 = 0x4c47_03d4;
    /// The divider put back (only after this driver wrote `HUB_P0`), 4 values: the word read
    /// (u32::MAX: failed), the word written (`HUB_IDLE`; 0: none, it no longer read `HUB_P0`),
    /// the word read back (0: none), and where: 1 the way down, 2 a guard trip, 3 a failed or
    /// ended climb, 4 teardown, 5 at once after a bad read back.
    pub const HUB_OFF: u32 = 0x4c47_03d5;
    /// The application clock limit (`Rtos::follow_limit`), before a move, 5 values: the limit
    /// (kHz of the doubled GPC clock; u32::MAX: none), the rung held, the rung the limit
    /// allows, the rung the plan holds without a limit, the GPC clock of the rung moved to
    /// (kHz). Then `RUNG`, the requests, `RUNG_ARRIVAL` and `POINT_RAILS` as for every move.
    pub const LIMIT_MOVE: u32 = 0x4c47_03d6;
    /// After that move, 4 values: the rung moved to, the outcome (`gp100_ladder::Outcome` as
    /// 0 arrived, 1 not arrived, 2 rails, 3 not sent; 4 an error or a guard trip during the
    /// move; 5 a move up taken as arrived, held low, after `RUNG_HELD_LOW`), the ms the move
    /// took (under the node lock), the rung the card is at. Not arrived or rails on a move
    /// up, not arrived on a move down: `LIMIT_BACK` follows. Rails on a move down:
    /// `HOLD_END` (reason 4) follows, the plan walked down to rung 0 and stopped holding. Not
    /// sent: the card stays at the rung it held, and the same rung is not tried again until
    /// the limit changes or `LIMIT_EXPIRED` (600 s).
    pub const LIMIT_DONE: u32 = 0x4c47_03d7;
    /// The limit asks for a move that is not made now, 3 values, noted once per reason and
    /// rung: the reason (1 controllers on, 2 the transport not ready or failed, 3 no request
    /// buffer), the rung held, the rung the limit allows.
    pub const LIMIT_SKIPPED: u32 = 0x4c47_03d8;
    /// After a limit move that was sent and did not arrive (`LIMIT_DONE` outcome 1, or 2 on a
    /// move up), the checked move back to the rung held before (clocks first after a move up,
    /// voltage first after a move down), 4 values: the rung that failed, the outcome of the
    /// move back (as `LIMIT_DONE`), the ms since the failed move started, the rung the card is
    /// at. Outcome 0: that rung is held, and the failed rung is not tried again until the
    /// limit changes or `LIMIT_EXPIRED` (600 s). Any other: `HOLD_END` (reason 4) follows.
    pub const LIMIT_BACK: u32 = 0x4c47_03d9;
    /// Idle clocks (`gp100_pmu_idle_s`): no engine worked for the idle time, the target is
    /// rung 0 now (`LIMIT_MOVE` and `LIMIT_DONE` follow at once, in the same tick), 4 values:
    /// the ms without work, the rung held, the engines looked at (`ENGINE_STATUS` indices as
    /// a mask), the GR status word of the last look.
    pub const IDLE: u32 = 0x4c47_03da;
    /// Idle clocks: work seen while idle, the target is the application clock limit's again
    /// (`LIMIT_MOVE` and `LIMIT_DONE` follow at once; their ms is the move back), 4 values:
    /// the ms the target was rung 0, what saw the work (bit 31: GR status; bit 30
    /// (`gp100_idle::WOKE_BY_START`): a compute client start, `gp100_idle_wake_alloc`; else the
    /// engine's `ENGINE_STATUS` index), its word (for bit 30: the looks in this hold that saw a
    /// start, this one included), the rung held.
    pub const WOKE: u32 = 0x4c47_03db;
    /// Idle clocks stay off for this hold (once), 2 values: why (1 no engine in the device
    /// info, 2 a device info read failed, 3 the idle drop to rung 0 did not arrive and the card
    /// went back up), the word or error (the rung for 3).
    pub const IDLE_OFF: u32 = 0x4c47_03dc;
    /// After `LIMIT_BACK` outcome 0 (a move up failed, the way back arrived), 4 values: the
    /// rung that failed, the rung held, the highest rung limit moves now go to
    /// (`gp100_app_clock::lowered_ceiling`), the failed moves up in a row (at
    /// `gp100_app_clock::MAX_UP_FAILURES`, or a ceiling below the floor rung: no move up and
    /// no idle drop until the application clock limit changes; the value is then the failed
    /// moves up in a row, else 0). A kernel warning says the same (`nv_rs_gp100_limit_log`).
    pub const LIMIT_CEILING: u32 = 0x4c47_03dd;
    /// Right after `RUNG_ARRIVAL` of a move whose clock did not arrive (only then), 4 values
    /// (`gp100_move_watch::Watch::watch_notes`): the non-zero samples outside 0.2 % of the
    /// rung's clock, the lowest non-zero sample (0: none), the gaps over
    /// `gp100_move_watch::GAP_MAX_MS` between two samples (the node lock was busy), the
    /// longest gap in ms. Nothing else changes.
    pub const RUNG_WATCH: u32 = 0x4c47_03de;
    /// A limit move up taken as arrived although its clock stayed just under the rung
    /// (`gp100_held_low`: the two rungs have the same rails, every request and sample
    /// answered 0, the watch ran its full time, every sample steady between the origin's clock
    /// less 0.2 % and the target's clock less 0.2 %), right after `RUNG_WATCH`, `MOVE_MISSED`
    /// and the `POINT_RAILS` that read both rails at their targets, 6 values: the rung, the origin
    /// rung's GPC clock, the rung's GPC clock (kHz), the lowest and highest sample (kHz), the
    /// samples. `LIMIT_DONE` follows with outcome 5: the card holds the rung, no way back, no
    /// lowered ceiling, the failed-moves-up count unchanged.
    pub const RUNG_HELD_LOW: u32 = 0x4c47_0458;
    /// `gp100_app_clock::COOLDOWN_MS` (600 s) after a failure, before the next limit move is
    /// worked out, 3 values: the kind (1 the ceiling `LIMIT_CEILING` lowered is lifted; 2 the
    /// rung `LIMIT_BACK` outcome 0 or `LIMIT_DONE` outcome 3 blocked may be tried again), the
    /// rung (1: the ceiling that was in force; 2: the rung no longer blocked), then the failed
    /// moves up in a row, which the lift keeps (`MAX_UP_FAILURES` in a row stop the moves up
    /// for good; a stop never expires).
    pub const LIMIT_EXPIRED: u32 = 0x4c47_0459;
    /// Right after `RUNG_ARRIVAL` of a move that arrived by the samples a busy node lock let
    /// through (`gp100_move_watch::Watch::starved_on_target`: at least one gap over
    /// `GAP_MAX_MS`, and at the watch's end the last run of samples within 0.2 % spans at least
    /// `ARRIVAL_STABLE_MS` with nothing off target after it), 3 values: the ms from the run's
    /// first sample to the arrival, the gaps over `GAP_MAX_MS`, the longest gap (ms). The
    /// move then goes on as an arrival (its voltage request, `POINT_RAILS`). `RUNG_ARRIVAL`'s
    /// ms is then the watch's end.
    pub const RUNG_GAPS: u32 = 0x4c47_045a;
    /// A move whose clock did not arrive, right after `RUNG_WATCH` and before anything else
    /// (the way back, `LIMIT_DONE`), 3 values: the rung, the GPU temperature (°C, the sensor
    /// nvidia-smi shows, BAR0 0x20400; u32::MAX: no reading), then 1 when both rails are read
    /// back next (`POINT_RAILS`, read only: firmware rail 0 and 1, host VID and PWM, then the
    /// two values expected, which are the move's targets when the voltage went first and the
    /// origin rung's when the clocks went first), 0 when not (a sample request was refused or
    /// the transport failed). `RUNG_HELD_LOW` or `STAGE_HELD_LOW` may follow.
    pub const MOVE_MISSED: u32 = 0x4c47_045b;
    /// Hold sampling (`gp100_pmu_sample`), at every change of a sample into or out of more
    /// than 0.2 % under the held clock (`HoldSamples::low_edge`; the first `MAX_LOW_EDGES` =
    /// 64 changes of the hold; `SAMPLE_LOW` still notes the first low sample as before), 6
    /// values: 1 into low or 0 out of it, ms into the hold, the counter (kHz), the held clock
    /// (kHz), the GPU temperature (°C as in `MOVE_MISSED`; u32::MAX: no reading), the change's
    /// number in the hold.
    pub const SAMPLE_EDGE: u32 = 0x4c47_045c;
    /// The host's thermal ceiling (`gp100_thermal`, `Rtos::thermal_tick`, once a second from
    /// the park loop while the plan holds), at every change, 5 values: the kind (1 engaged:
    /// `TRIP_READINGS` = 3 readings in a row at or above the threshold; 2 released: every
    /// reading `RELEASE_BELOW_C` = 5 C or more under it for `RELEASE_MS` = 30 s; 3 a reading
    /// that is not a temperature, once per run of them, neither trips nor releases), the GPU
    /// temperature (°C; u32::MAX for 3), the threshold (°C: 82, or `gp100_thermal_c` 50..82),
    /// the rung held, the rung limit moves now go to at most (the floor rung for 1; u32::MAX:
    /// no thermal ceiling). For 1 the move down follows at the next hold tick that gets the
    /// node lock (`LIMIT_MOVE`, `LIMIT_DONE`), for 2 the move back up.
    pub const THERMAL: u32 = 0x4c47_045d;
    /// The plan's move up to stage 1 taken as held although its clock stayed at the clock of
    /// the rung below (`gp100_held_low::Stage`: that rung is the stage's twin, every request
    /// and sample answered 0, the watch ran its full time and its last samples, at least
    /// `MIN_SAMPLES`, are steady within 0.2 % of the twin's clock), right after `RUNG_WATCH`,
    /// `MOVE_MISSED` and the `POINT_RAILS` that read both rails at the stage's targets, 7
    /// values: the stage (1), its rung, its GPC clock (kHz), the lowest and highest sample of
    /// that last run (kHz), the GPU temperature (°C as in `MOVE_MISSED`; u32::MAX: no
    /// reading), the samples in the run. `PLAN_STAGE` follows with stage 1 held and 5 as why
    /// stage 2 was left (not tried), `LADDER_SUMMARY` with 1 (a stage is held) and rung 0 as
    /// the highest rung reached, then `HOLD`. A kernel warning says the same
    /// (`nv_rs_gp100_limit_log` 11). Seen on a card that is warm at the first climb.
    pub const STAGE_HELD_LOW: u32 = 0x4c47_045e;
}

/// The halt dump as notes (`note::HALT_*`). Process context.
pub(crate) fn note_halt_dump(
    pci: *mut c_void,
    source: u32,
    microseconds: u32,
    dump: &[u32; gp100_halt::WORDS],
) {
    use gp100_halt::range;
    note(pci, note::HALT_DUMP, source);
    note(pci, note::HALT_DUMP, microseconds);
    for (code, words) in [
        (note::HALT_FALCON, range::FALCON),
        (note::HALT_ERROR, range::ERROR),
        (note::HALT_QUEUES, range::QUEUES),
        (note::HALT_MAILBOX, range::MAILBOX),
        (note::HALT_DEBUG, range::DEBUG),
        (note::HALT_ICD, range::ICD),
        (note::HALT_TRACE, range::TRACE),
        (note::HALT_PORT, range::PORT),
    ] {
        for &word in &dump[words] {
            note(pci, code, word);
        }
    }
}

/// The ACR header words the descriptor gate relies on, as `note::ACR_HEADER` in this order:
/// non-secure code offset and size, data offset and size, secure code offset and size (the
/// tagged layout record's words 0/1, 2/3, 5/6), the patch location (signature bundle tag 0x3b,
/// an image offset), the descriptor offset (= the data offset), the patch location minus the
/// data offset, and the version-1 descriptor bytes the gate keeps clear.
#[inline(never)]
fn note_acr_header(pci: *mut c_void, acr: &AcrFirmware<'_>) {
    let code = acr.non_secure_code();
    let data = acr.dmem();
    let secure = acr.secure_code();
    let signature = acr.signature_offset() as u32;
    for value in [
        code.start,
        code.end - code.start,
        data.start,
        data.end - data.start,
        secure.start,
        secure.end - secure.start,
        signature,
        data.start,
        signature.wrapping_sub(data.start),
        gp100_rtos::V1_DESCRIPTOR_BYTES,
    ] {
        note(pci, note::ACR_HEADER, value);
    }
}

/// The signed ACR records of gp100.fw, in `stock_load` order: image (tag 0x23), layout (0x18),
/// production (0x3d) and debug (0x39) signatures, patch location (0x3b) and index (0x3a).
pub(crate) const ACR_RECORDS: [(u32, usize); 6] = [
    (0x114fb60, 0x3000),
    (0x114fb78, 0x24),
    (0x114fc50, 0x10),
    (0x114fc68, 0x10),
    (0x114fc80, 0x04),
    (0x114fc98, 0x04),
];
/// Total bytes of `ACR_RECORDS` (GP107's set is 0x434c bytes).
pub(crate) const ACR_BYTES: usize = 0x304c;
const _: () = assert!(
    ACR_RECORDS[0].1
        + ACR_RECORDS[1].1
        + ACR_RECORDS[2].1
        + ACR_RECORDS[3].1
        + ACR_RECORDS[4].1
        + ACR_RECORDS[5].1
        == ACR_BYTES
);
const PACK: &[u8] = b"nvidia-rs/580.178.04/gp100.fw\0";
const REGION_BYTES: u32 = gp100_rtos::REGION_BYTES;
/// Pages of the PMU instance block (instance, root, 3 directories, 1 code leaf, 2 surface leaves).
pub(crate) const INSTANCE_PAGES: usize = 8;
const WATCH_NS: u64 = 2_000_000_000;
const MSGQ_HEAD: u32 = 0x10_a4c8;
const MSGQ_TAIL: u32 = 0x10_a4cc;
const SURFACE_ADDRESS_OFFSET: u64 = 0x1_0600;
const FUSE_C04: u32 = 0x2_1c04;
const IRQSTAT: u32 = PMU + 0x008;
const IRQ_SWGEN0: u32 = 0x40;

fn note(pci: *mut c_void, code: u32, value: u32) {
    unsafe { nv_rs_bringup_note(pci, code, value) };
}

/// `gp100_pmu_step` bit 9: stock's PMU idle counter writes (`gp100_replay::PMU_IDLE`), noted
/// (`note::PMU_IDLE`: the moment, then how many the lock took).
fn idle_counters(pci: *mut c_void, guard: &mut LockedGpuRegisters, moment: u32) {
    let written = gp100_replay::PMU_IDLE
        .iter()
        .filter(|&&(register, value)| guard.write(register, value).is_ok())
        .count();
    note(pci, note::PMU_IDLE, moment);
    note(pci, note::PMU_IDLE, written as u32);
}

/// The PMU instance block for the ACR and the RTOS: the ACR code at `CODE_VA` and the surface at
/// `SURFACE_VA`.
pub(crate) fn instance_tables(
    instance: u64,
    code: u64,
    code_bytes: usize,
    surface: u64,
    image: &mut [u8],
) -> Result<(), i32> {
    gp100_rtos::instance_tables(
        instance,
        &[
            (CODE_VA, code, code_bytes as u64),
            (SURFACE_VA, surface, u64::from(SURFACE_BYTES)),
        ],
        image,
    )
    .map_err(|_| -22)
}

/// The composer's heap state (the kernel's code generation rules forbid moving it by value).
struct Composer {
    workspace: ImageBuffer,
    composed: ImageBuffer,
    scratch: ImageBuffer,
}

#[inline(never)]
fn compose(pack: &Pack<'_>, inputs: &Gp100Inputs) -> Result<ImageBuffer, (u32, i32)> {
    let scratch_bytes = wpr_blob::gp100_scratch_bytes(pack).map_err(|_| (3, -22))?;
    let mut parts = Composer {
        workspace: ImageBuffer::allocate(core::mem::size_of::<Workspace>()).map_err(|e| (4, e))?,
        composed: ImageBuffer::allocate(core::mem::size_of::<Composed>()).map_err(|e| (4, e))?,
        scratch: ImageBuffer::allocate(scratch_bytes).map_err(|e| (4, e))?,
    };
    let mut shadow = ImageBuffer::allocate(REGION_BYTES as usize).map_err(|e| (4, e))?;
    let loader_out = &mut None;
    // Zeroed storage is a valid workspace; the description is written field by field.
    let (workspace, composed) = unsafe {
        let composed = parts.composed.ptr.cast::<Composed>().as_ptr();
        (&raw mut (*composed).total_bytes).write(0);
        (&raw mut (*composed).count).write(0);
        (&raw mut (*composed).request.logical_bytes).write(0);
        (&raw mut (*composed).request.allocation_bytes).write(0);
        (&raw mut (*composed).request.alignment).write(0);
        (&raw mut (*composed).request.attributes).write([0, 0]);
        for index in 0..wpr_blob::MAX_CLIENTS {
            (&raw mut (*composed).clients[index]).write(core::hint::black_box(None));
        }
        (
            &mut *parts.workspace.ptr.cast::<Workspace>().as_ptr(),
            &mut *composed,
        )
    };
    wpr_blob::compose_gp100_into(
        pack,
        inputs,
        workspace,
        parts.scratch.bytes_mut(),
        shadow.bytes_mut(),
        composed,
        loader_out,
    )
    .map_err(|_| (5, -22))?;
    let loader = loader_out.ok_or((5, -22))?;
    if composed.count != 3 || composed.total_bytes > REGION_BYTES {
        return Err((6, -27));
    }
    // BOOTVEC is read back from the composed image's PMU header at the start.
    if gp100_rtos::pmu_boot_vector(shadow.bytes()) != Some(loader.bootloader_imem_offset) {
        return Err((6, -22));
    }
    Ok(shadow)
}

/// The six ACR records decoded and concatenated.
#[inline(never)]
fn acr_records(pack: &Pack<'_>) -> Result<ImageBuffer, i32> {
    let mut records = ImageBuffer::allocate(ACR_RECORDS.iter().map(|entry| entry.1).sum())?;
    let mut output = records.bytes_mut();
    for (key, size) in ACR_RECORDS {
        let record = decode_firmware_record(pack, key)?;
        let record = record
            .bytes()
            .filter(|bytes| bytes.len() == size)
            .ok_or(-22)?;
        let (target, tail) = output.split_at_mut(size);
        for (byte, source) in target.iter_mut().zip(record) {
            *byte = core::hint::black_box(*source);
        }
        output = tail;
    }
    Ok(records)
}

/// GP100 PMU RTOS firmware: the v1 WPR image for the protected region at `shadow + REGION_BYTES`
/// (written to both the shadow and the protected region by the stage), the 580 ACR load with the
/// version-1 descriptor (region and shadow fields), and the linux-firmware gm200 unload as today.
/// Steps noted on failure: 1 pack request, 2 pack format, 3 scratch size, 4 allocation, 5 compose,
/// 6 image larger than the region, 7 ACR records, 8 acr/bl, 9 ACR parse or DMA bounds, 10 the
/// v1 descriptor does not fit before the signature in the data section (`note::ACR_HEADER`),
/// 11 load image, 12 unload firmware, 13 unload parse, 14 code window.
#[inline(never)]
pub(crate) unsafe fn prepare(
    pci: *mut c_void,
    shadow: u64,
    debug_device: bool,
    pmu_hwcfg: u32,
) -> Result<PreparedFirmware, i32> {
    let step = |step: u32, error: i32| {
        note(pci, note::PREPARE_STEP, step);
        note(pci, note::PREPARE_ERROR, error as u32);
        error
    };
    let protected = shadow.checked_add(u64::from(REGION_BYTES)).ok_or(-22)?;
    let loaded = unsafe { LoadedPack::request_named(pci, PACK) }.map_err(|error| match error {
        crate::firmware_pack::Error::Request(errno) => step(1, errno),
        crate::firmware_pack::Error::Format(_) => step(2, -22),
    })?;
    let pack = loaded.pack().map_err(|_| step(2, -22))?;
    let mode = plan_settings(pci).rtos;
    note(pci, note::MODE, mode);
    let inputs = Gp100Inputs {
        region_base: protected,
        pmu_debug_word: if debug_device { 0x10_0000 } else { 0 },
        pmu_hwcfg,
        lazy_graphics: mode >= 2,
    };
    let image = compose(&pack, &inputs).map_err(|(s, e)| step(s, e))?;
    if mode == 4 {
        // Outside the register lock (`request_firmware` may sleep); `RtosStorage::allocate`
        // takes the copy for this device.
        if let Some(image) = unsafe { request_replay(pci) } {
            replay_slots::put(pci, image.bytes());
        }
    }
    note(pci, note::WPR_TOTAL, image.size as u32);
    let load_ucode = LoadUcode::Nvidia(acr_records(&pack).map_err(|e| step(7, e))?);
    unsafe {
        let load_boot =
            FirmwareBytes::request(pci, gp100_file!("acr/bl")).map_err(|e| step(8, e))?;
        let acr = load_ucode.parse(&load_boot).map_err(|e| step(9, e))?;
        validate_acr_dma(&acr).map_err(|e| step(9, e))?;
        note_acr_header(pci, &acr);
        if !gp100_rtos::descriptor_clear_of_signature(acr.signature_offset(), acr.dmem()) {
            return Err(step(10, -22));
        }
        let mut load = ImageBuffer::allocate(acr.image_size()).map_err(|e| step(11, e))?;
        acr.prepare_load(shadow, protected, REGION_BYTES, debug_device, load.bytes_mut())
            .map_err(|_| step(11, -22))?;
        let unload =
            FirmwareBytes::request(pci, gp100_file!("acr/ucode_unload")).map_err(|e| step(12, e))?;
        let unload_boot =
            FirmwareBytes::request(pci, gp100_file!("acr/bl")).map_err(|e| step(12, e))?;
        let recovery =
            AcrFirmware::parse(unload.bytes(), unload_boot.bytes()).map_err(|_| step(13, -22))?;
        validate_acr_dma(&recovery).map_err(|e| step(13, e))?;
        if acr.image_size() > ACR_CODE_BYTES || recovery.image_size() > ACR_CODE_BYTES {
            return Err(step(14, -27));
        }
        drop(acr);
        note(pci, note::PHASE, 1);
        Ok(PreparedFirmware {
            load_ucode,
            load_boot,
            shadow: image,
            load,
            unload,
            unload_boot,
        })
    }
}

/// Mode 4: the stage 3 image copies between `prepare` (outside the register lock) and
/// `RtosStorage::allocate` (under it), one per device. A heap copy holds its length in the first
/// 8 bytes. A copy that is never taken is freed by the next `put` for the same device.
mod replay_slots {
    use core::{
        ffi::c_void,
        ptr::null_mut,
        sync::atomic::{AtomicPtr, Ordering},
    };

    use super::super::super::{nv_rs_rom_buffer_alloc, nv_rs_rom_buffer_free};

    const SLOTS: usize = 8;
    static OWNER: [AtomicPtr<c_void>; SLOTS] = [const { AtomicPtr::new(null_mut()) }; SLOTS];
    static COPY: [AtomicPtr<u8>; SLOTS] = [const { AtomicPtr::new(null_mut()) }; SLOTS];

    fn slot(pci: *mut c_void, claim: bool) -> Option<usize> {
        if let Some(index) = OWNER
            .iter()
            .position(|owner| owner.load(Ordering::Acquire) == pci)
        {
            return Some(index);
        }
        if !claim {
            return None;
        }
        OWNER.iter().position(|owner| {
            owner
                .compare_exchange(null_mut(), pci, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
        })
    }

    /// Keeps a copy of `bytes` for `pci` (nothing when no slot or no memory is free).
    pub(super) fn put(pci: *mut c_void, bytes: &[u8]) {
        let Some(index) = slot(pci, true) else {
            return;
        };
        let copy = unsafe { nv_rs_rom_buffer_alloc(bytes.len() + 8) }.cast::<u8>();
        if !copy.is_null() {
            unsafe {
                copy.cast::<u64>().write_unaligned(bytes.len() as u64);
                for (index, &byte) in bytes.iter().enumerate() {
                    copy.add(8 + index).write_volatile(byte);
                }
            }
        }
        let old = COPY[index].swap(copy, Ordering::AcqRel);
        if !old.is_null() {
            unsafe { nv_rs_rom_buffer_free(old.cast()) };
        }
    }

    /// Takes the copy kept for `pci`: (allocation, image bytes), or null.
    pub(super) fn take(pci: *mut c_void) -> (*mut u8, usize) {
        let Some(index) = slot(pci, false) else {
            return (null_mut(), 0);
        };
        let copy = COPY[index].swap(null_mut(), Ordering::AcqRel);
        OWNER[index].store(null_mut(), Ordering::Release);
        if copy.is_null() {
            return (null_mut(), 0);
        }
        (copy, unsafe { copy.cast::<u64>().read_unaligned() } as usize)
    }
}

/// `gp100_pmu_ladder` as given: 0 recorded per-card tables, 1 withheld, other values refused.
fn ladder_parameter() -> u32 {
    unsafe { nv_rs_gp100_pmu_ladder() }
}

/// Whether the recorded per-card tables (ladder, plan, outer limit, first and second point
/// voltages) may be used. Only 0 allows them; 1 withholds them and any other value is refused
/// everywhere they would be consulted.
fn ladder_recorded() -> bool {
    ladder_parameter() == 0
}

/// The four parameters as loaded (`plan_default::AUTO` where not given).
fn given_settings() -> Settings {
    unsafe {
        Settings {
            rtos: nv_rs_gp100_pmu_rtos(),
            step: nv_rs_gp100_pmu_step(),
            perf: nv_rs_gp100_pmu_perf(),
            hub: nv_rs_gp100_pmu_hub(),
        }
    }
}

/// `gp100_pmu_rtos`, `gp100_pmu_step`, `gp100_pmu_perf` and `gp100_pmu_hub` in force for this
/// device's bring-up: `Settings::PLAN` while `adapter_start` has marked it (`plan_choice`, a
/// plain load whose card passed `choose_plan`), otherwise the parameters with every one not
/// given as 0 (`Settings::explicit`, what each value meant before `AUTO`).
pub(crate) fn plan_settings(pci: *mut c_void) -> Settings {
    if plan_choice::marked(pci) {
        Settings::PLAN
    } else {
        given_settings().explicit()
    }
}

/// The choice of `plan_default::choose` for this device, and the bus it was made for (0 when the
/// address could not be read). With none of the four parameters given: the card's plan at its
/// address with the `gp100_pmu_plan_top` in force, then its private image loaded (no warning
/// when it is missing) and checked as `replay` checks it. Nothing touches the card.
///
/// # Safety
/// As `FirmwareBytes::request` (sleepable process context, no spinlock held).
pub(crate) unsafe fn choose_plan(pci: *mut c_void) -> (Choice, u8) {
    let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
    let choice = plan_default::choose(given_settings(), || {
        let known = unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) };
        let address = known.then_some((domain, bus, dev, func));
        let plan_top = unsafe { nv_rs_gp100_pmu_plan_top() };
        plan_default::check_card_with_ladder(address, pci_ids(pci), plan_top, ladder_parameter())?;
        let mut name = [0u8; gp100_replay::IMAGE_NAME_BYTES];
        let used = gp100_replay::image_name(bus, &mut name);
        let file = unsafe { FirmwareBytes::request_nowarn(pci, &name[..used]) };
        plan_default::check_image(file.as_ref().map(FirmwareBytes::bytes).map_err(|e| *e))
    });
    (choice, bus)
}

/// The card's PCI (vendor, device); (0, 0) when they could not be read.
fn pci_ids(pci: *mut c_void) -> (u16, u16) {
    let ids = unsafe { nv_rs_pci_ids(pci) };
    ((ids >> 16) as u16, ids as u16)
}

/// The devices whose bring-up runs the plan by the automatic choice (`plan_settings`), marked by
/// `adapter_start` for the length of one runtime start, from before `prepare` to after teardown.
pub(crate) mod plan_choice {
    use core::{
        ffi::c_void,
        ptr::null_mut,
        sync::atomic::{AtomicPtr, Ordering},
    };

    const SLOTS: usize = 8;
    static MARKED: [AtomicPtr<c_void>; SLOTS] = [const { AtomicPtr::new(null_mut()) }; SLOTS];

    /// Marks `pci`; false when every slot is taken (the caller then keeps the boot clocks).
    pub(crate) fn mark(pci: *mut c_void) -> bool {
        if pci.is_null() {
            return false;
        }
        marked(pci)
            || MARKED.iter().any(|slot| {
                slot.compare_exchange(null_mut(), pci, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
            })
    }

    pub(crate) fn marked(pci: *mut c_void) -> bool {
        !pci.is_null() && MARKED.iter().any(|slot| slot.load(Ordering::Acquire) == pci)
    }

    pub(crate) fn clear(pci: *mut c_void) {
        for slot in &MARKED {
            let _ = slot.compare_exchange(pci, null_mut(), Ordering::AcqRel, Ordering::Acquire);
        }
    }
}

/// Mode 4: the private per-card stage 3 image, if installed (never part of the repository).
/// Absent is not an error here; the step refuses to run without it.
///
/// # Safety
/// As `FirmwareBytes::request` (sleepable process context, no spinlock held).
unsafe fn request_replay(pci: *mut c_void) -> Option<FirmwareBytes> {
    let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
    if !unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) } {
        note(pci, note::REPLAY_IMAGE, (-19i32) as u32);
        return None;
    }
    let mut name = [0u8; gp100_replay::IMAGE_NAME_BYTES];
    let used = gp100_replay::image_name(bus, &mut name);
    match unsafe { FirmwareBytes::request(pci, &name[..used]) } {
        Ok(image) => {
            note(pci, note::REPLAY_IMAGE, 0);
            note(pci, note::REPLAY_IMAGE, image.bytes().len() as u32);
            Some(image)
        }
        Err(errno) => {
            note(pci, note::REPLAY_IMAGE, errno as u32);
            None
        }
    }
}

/// Register reads for `pmu_level::clock_domain_13_khz`; writes are refused.
struct ReadOnly<'g>(&'g mut LockedGpuRegisters);

impl RegisterIo for ReadOnly<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.0.read(offset).map_err(|_| NvStatus(0xffff))
    }
    fn write32(&mut self, _offset: u32, _value: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

/// The watched registers of a rails window, in its order.
type Readings = [u32; gp100_guard::MAX_WATCHED];

fn read_rails(guard: &mut LockedGpuRegisters, window: &Window) -> Result<Readings, i32> {
    let mut now = [0; gp100_guard::MAX_WATCHED];
    for (value, watched) in now.iter_mut().zip(window.watched()) {
        *value = guard.read(watched.register)?;
    }
    Ok(now)
}

/// Both regulators as the host reads them, µV: rail 0 from the seven GPIO VID lines (0: not
/// driven), rail 1 from the PWM.
fn host_rails(guard: &mut LockedGpuRegisters) -> Result<[u32; point::RAILS], i32> {
    let pwm = read_pwm(guard)?;
    let mut lines = [0u32; 7];
    for (line, register) in lines.iter_mut().zip(gp100_guard::VID_LINES) {
        *line = guard.read(register)?;
    }
    Ok([
        gp100_guard::vid_code(&lines).map_or(0, gp100_guard::vid_microvolts),
        gp100_guard::pwm_microvolts(pwm.duty1(), pwm.0[2]),
    ])
}

fn read_pwm(guard: &mut LockedGpuRegisters) -> Result<Pwm, i32> {
    let mut words = [0; 4];
    for (word, register) in words.iter_mut().zip(PWM) {
        *word = guard.read(register)?;
    }
    Ok(Pwm(words))
}

/// The RTOS of one runtime cycle: the watchdog snapshot and cap, the surface and the state.
pub(crate) struct Rtos {
    pci: *mut c_void,
    boot_vector: u32,
    surface: u64,
    cap: u32,
    snapshot: Option<Pwm>,
    /// The PMU CPU was started and has not been reset since.
    running: bool,
    phase: u32,
    /// `gp100_pmu_rtos`: 2 bootstraps GPCCS/FECS through the RTOS (`bootstrap_graphics`), 3 also
    /// runs the stage 2 queries (`query_board`).
    mode: u32,
    /// Mode 3: the FBQ transport on the heap, kept from the bootstrap to the queries (null
    /// otherwise; freed with the storage).
    transport: *mut pmu_fbq::Transport,
    /// Mode 3: `gp100_pmu_query`, the stage 2 plan (`gp100_rtos::query_plan`).
    query: u32,
    /// The always-on guard, from the CPU start to the PMU reset (`retire_guard`).
    guard: Option<Guard>,
    /// `gp100_pmu_guard_test`: ms from the guard start to the trip test (0 off), and
    /// `gp100_pmu_guard_test_rail`: 0 PWM, 1 GPIO-VID.
    guard_test: u32,
    guard_test_rail: u32,
    /// `gp100_pmu_vid_floor` (0: snapshot code - 3; never below 32).
    vid_floor_parameter: u32,
    /// Both regulators' window (`gp100_guard::Window`), filled at arm with the snapshot.
    window: Window,
    /// The setting both regulators go back to: the boot voltages at arm, then the ones of the
    /// highest clock that may run (`keep`).
    way_back: WayBack,
    /// The guard latch bits once a check has seen them (they stay after the guard is retired).
    latched: u32,
    /// Mode 4: `gp100_pmu_step`, and the heap copy of the private image (null when absent;
    /// the image starts 8 bytes in).
    step: u32,
    replay: *mut u8,
    replay_bytes: usize,
    /// Step 15: `gp100_pmu_point` and the hold limit (`gp100_pmu_hold_s`, s).
    point_parameter: u32,
    hold_limit_s: u32,
    /// Step 15: `gp100_pmu_margin` steps in µV, added to every rung's targets (`check_move_with`
    /// refuses more than `MARGIN_MAX_STEPS`).
    margin_uv: u32,
    /// Step 15: the rung the card is at (`NO_RUNG` before the ladder), held until `release`.
    rung: u32,
    /// `rung` was reached (clock arrived, rails read back), not only asked for
    /// (`LegEnd::rung_known`).
    rung_known: bool,
    holding: bool,
    hold_ns: u64,
    /// The guard window's voltages the ladder was checked against.
    ladder_cap_uv: [u32; point::RAILS],
    /// A walk down that did not reach rung 0, or not verifiably: `finish` leaves both regulators
    /// where they are (at or above the voltage of the clocks last asked for) instead of the boot
    /// voltages.
    stuck: bool,
    /// `gp100_pmu_pwm_cap` as given (0: not given), for the plan's window, which it can only
    /// tighten.
    pwm_cap_parameter: u32,
    /// `gp100_pmu_perf` (None: a value that is refused).
    perf: Option<Perf>,
    /// The card's built-in plan when `perf` asks for one (None otherwise, or for a card without
    /// one). With it the climb and every way down are one move each (`Plan::check_jump`).
    plan: Option<Plan>,
    /// `gp100_pmu_plan_top` as given (noted in `PERF_PLAN`).
    plan_top_parameter: u32,
    /// The card's outer limit (µV; 0: a card without one), applied to the guard window at arm
    /// in every mode.
    outer_uv: u32,
    /// `gp100_pmu_sample` (0: off) and what the hold's samples saw; `HOLD_SAMPLES` noted once.
    sample_parameter: u32,
    samples: HoldSamples,
    samples_noted: bool,
    /// `gp100_pmu_ctrl` as given, as read (None: refused), and true while the controllers are
    /// on.
    ctrl_parameter: u32,
    ctrl: Option<Ctrl>,
    ctrl_on: bool,
    /// `gp100_pmu_hub` as given, and true while this driver's `HUB_P0` may be in the divider
    /// (from the write until it is put back).
    hub_parameter: u32,
    hub_written: bool,
    /// The application clock limit in force (kHz of the doubled GPC clock; None: none), as the
    /// hold tick's caller last gave it (`set_clock_limit`).
    clock_limit: Option<u32>,
    /// The rung the plan's climb held (`NO_RUNG`: no hold): the rung held without a limit, and
    /// the highest a limit move may go.
    plan_rung: u32,
    /// The rung a limit move last refused unsent, or that failed on the way up and was left
    /// again (`gp100_app_clock::Blocked`): not tried again until the limit changes or
    /// `gp100_app_clock::COOLDOWN_MS` passed (`expire_limits`).
    limit_blocked: Option<gp100_app_clock::Blocked>,
    /// The last `LIMIT_SKIPPED` noted (reason << 16 | rung; 0: none).
    limit_skipped: u32,
    /// `gp100_pmu_idle_s` as ms, with the plan only (0: idle clocks off).
    idle_after_ms: u64,
    /// The `ENGINE_STATUS` indices of the engines (`gp100_idle::engine_mask`; `NO_ENGINES`:
    /// not read yet).
    idle_engines: u32,
    /// Idle or not, from the looks (`idle_look`).
    idle_watch: IdleWatch,
    /// `IDLE_OFF` noted.
    idle_off_noted: bool,
    /// `gp100_idle_wake_alloc`: compute client starts count as work.
    wake_on_start: bool,
    /// The GPU's compute client start count, as the park loop last passed it.
    client_starts: u32,
    /// Starts at the looks (`gp100_idle::StartWatch`).
    start_watch: gp100_idle::StartWatch,
    /// The looks in this hold that saw a start (wrapping).
    start_looks: u32,
    /// Failed limit moves up in this hold: the lowered ceiling and the count
    /// (`gp100_app_clock::UpFailures`), until the application clock limit changes (the
    /// ceiling also lifts after `gp100_app_clock::COOLDOWN_MS`).
    up_failures: gp100_app_clock::UpFailures,
    /// The move in its arrival watch (`move_begin` to `move_end`; one at a time per card).
    pending: Pending,
    /// A limit move (or its way back) in its watch, taken on by the hold's ticks and polls
    /// (`watch_step`): its request buffer, kept until the leg ends (null: none), the leg, and
    /// since when (`LIMIT_DONE`/`LIMIT_BACK` ms).
    watch_buffer: *mut u8,
    watch_leg: LimitLeg,
    watch_started_ns: u64,
    /// `gp100_pwr_cap`: on, and the power cap governor (`gp100_power_cap::Governor`), whose
    /// ceiling the limit moves use (`follow_limit`).
    cap_on: bool,
    governor: gp100_power_cap::Governor,
    /// The host's thermal ceiling (`gp100_thermal::Ceiling`, threshold from
    /// `gp100_thermal_c`), fed once a second by `thermal_tick`, applied by `follow_limit`.
    thermal: gp100_thermal::Ceiling,
    /// `gp100_util`: on (plan held, perfmon #15 not sent: its task would reset the counters),
    /// and the idle counter reader (`gp100_util::Reader`).
    util_on: bool,
    util: gp100_util::Reader,
    /// `gp100_pmgr` (`pmgr`): where the PMGR sequence is, the status GET's region header (from
    /// SET #8's record), the readings logged (`pmgr::NOTED_*`) and the last reading.
    pmgr: Pmgr,
    /// `gp100_pmgr` bits 1..4: THERM function 2 around PMGR, the SETs left out.
    pmgr_options: nv_rs_core::gpu::gp100_pmgr::Options,
    pmgr_head: [u8; nv_rs_core::gpu::gp100_pmgr::STATUS_HEAD_BYTES],
    pmgr_noted: u8,
    /// Status GETs answered 0 so far (`pmgr::GETS_NOTED`: only the first are noted).
    pmgr_gets: u32,
    pmgr_last_mw: Option<u32>,
    /// `gp100_pmu_i2c`: P100 board power session over the LS PMU I2C RPC (null when off or
    /// not a P100 with the VBIOS layout); owned allocation, freed in `RtosStorage::drop`.
    i2c: *mut crate::gp100_pmu_i2c::Session,
}

/// `Rtos::idle_engines` before the device info was read.
const NO_ENGINES: u32 = u32::MAX;

/// `Rtos::rung` before the ladder.
const NO_RUNG: u32 = u32::MAX;

/// Where the host clock divider is put back (`note::HUB_OFF`'s last value).
mod hub_at {
    pub(super) const DOWN: u32 = 1;
    pub(super) const TRIP: u32 = 2;
    pub(super) const CLIMB: u32 = 3;
    pub(super) const TEARDOWN: u32 = 4;
    pub(super) const AT_ONCE: u32 = 5;
}

/// The `Rtos` of a cycle on the heap, so the cycle owner does not grow by its size (the kernel's
/// code generation rules forbid moving large values).
pub(crate) struct RtosStorage(core::ptr::NonNull<Rtos>);

impl Drop for RtosStorage {
    fn drop(&mut self) {
        unsafe {
            // Normally retired by `stop`; a rollback that drops the storage retires it here.
            (*self.0.as_ptr()).retire_guard();
            let transport = (*self.0.as_ptr()).transport;
            if !transport.is_null() {
                nv_rs_rom_buffer_free(transport.cast());
            }
            let replay = (*self.0.as_ptr()).replay;
            if !replay.is_null() {
                nv_rs_rom_buffer_free(replay.cast());
            }
            crate::gp100_pmu_i2c::free((*self.0.as_ptr()).i2c);
            nv_rs_rom_buffer_free(self.0.as_ptr().cast());
        }
    }
}

impl RtosStorage {
    /// `wpr_image` is the composed image; BOOTVEC is its PMU header's bootloader IMEM offset.
    #[inline(never)]
    pub(crate) fn allocate(pci: *mut c_void, wpr_image: &[u8], surface: u64) -> Result<Self, i32> {
        let boot_vector = gp100_rtos::pmu_boot_vector(wpr_image).ok_or(-22)?;
        let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
        let known = unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) };
        let table = if known {
            gp100_rtos::duty_cap(domain, bus, dev, func)
        } else {
            gp100_rtos::duty_cap(u16::MAX, 0, 0, 0)
        };
        // The four plan parameters as chosen for this bring-up (`plan_settings`).
        let settings = plan_settings(pci);
        let perf = Perf::from_parameter(settings.perf);
        let plan_top_parameter = unsafe { nv_rs_gp100_pmu_plan_top() };
        // Only on the board the ladders were made on; the card's own data is checked before
        // the first voltage request (`Rtos::ladder_refused`).
        let (vendor, device) = pci_ids(pci);
        let board = ladder::ladder_board(vendor, device);
        let recorded = ladder_recorded();
        let plan = match (perf, PlanTop::from_parameter(plan_top_parameter)) {
            (Some(Perf::UntilTeardown | Perf::TimeLimit), Some(top))
                if known && board && recorded =>
            {
                ladder::plan(domain, bus, dev, func, top)
            }
            _ => None,
        };
        let ctrl_parameter = unsafe { nv_rs_gp100_pmu_ctrl() };
        let ctrl = Ctrl::from_parameter(ctrl_parameter);
        let card_outer = if recorded {
            known.then(|| ladder::outer_limit_uv(domain, bus, dev, func)).flatten()
        } else {
            None
        };
        // Controllers-on mode: the guard's outer limit is NVIDIA's maximum under load (850 mV);
        // the plan keeps the card's own (`Plan::outer_uv`), so its targets are unchanged.
        let outer = match (ctrl, plan) {
            (Some(Ctrl::On), Some(_)) => ladder::ctrl_outer_uv(card_outer),
            _ => card_outer,
        };
        let outer_uv = outer.unwrap_or(0);
        let hold_parameter = unsafe { nv_rs_gp100_pmu_hold_s() };
        let hold_limit_s = perf.map_or(ladder::hold_limit_s(hold_parameter), |perf| {
            perf.hold_limit_s(hold_parameter)
        });
        // The plan's margin is built in; `gp100_pmu_margin` is for the ladder.
        let margin_uv = plan.map_or_else(
            || unsafe { nv_rs_gp100_pmu_margin() }.saturating_mul(point::STEP_UV),
            |plan| plan.margin_uv,
        );
        // `gp100_pmu_pwm_cap` (0: the table), never above duty 112 (1.0 V).
        let cap = gp100_guard::pwm_cap(unsafe { nv_rs_gp100_pmu_pwm_cap() }, table);
        let storage = unsafe { nv_rs_rom_buffer_alloc(core::mem::size_of::<Rtos>()) };
        let storage = core::ptr::NonNull::new(storage.cast::<Rtos>()).ok_or(-12)?;
        let mode = settings.rtos;
        // Mode 4: the image copy `prepare` kept for this device (owned by the storage now).
        let (copy, copy_bytes) = replay_slots::take(pci);
        // Field by field into the zeroed allocation (no value of the struct's size is moved).
        unsafe {
            let rtos = storage.as_ptr();
            (&raw mut (*rtos).pci).write(pci);
            (&raw mut (*rtos).boot_vector).write(boot_vector);
            (&raw mut (*rtos).surface).write(surface);
            (&raw mut (*rtos).cap).write(cap);
            (&raw mut (*rtos).snapshot).write(None);
            (&raw mut (*rtos).running).write(false);
            (&raw mut (*rtos).phase).write(1);
            (&raw mut (*rtos).mode).write(mode);
            (&raw mut (*rtos).transport).write(core::ptr::null_mut());
            (&raw mut (*rtos).query).write(nv_rs_gp100_pmu_query());
            (&raw mut (*rtos).guard).write(None);
            (&raw mut (*rtos).guard_test).write(nv_rs_gp100_pmu_guard_test());
            (&raw mut (*rtos).guard_test_rail).write(nv_rs_gp100_pmu_guard_test_rail());
            (&raw mut (*rtos).vid_floor_parameter).write(nv_rs_gp100_pmu_vid_floor());
            // `window` stays all zero (empty) until `arm`.
            (&raw mut (*rtos).way_back).write(WayBack::default());
            (&raw mut (*rtos).latched).write(0);
            (&raw mut (*rtos).step).write(settings.step);
            (&raw mut (*rtos).replay).write(copy);
            (&raw mut (*rtos).replay_bytes).write(copy_bytes);
            (&raw mut (*rtos).point_parameter).write(nv_rs_gp100_pmu_point());
            (&raw mut (*rtos).hold_limit_s).write(hold_limit_s);
            (&raw mut (*rtos).margin_uv).write(margin_uv);
            (&raw mut (*rtos).rung).write(NO_RUNG);
            (&raw mut (*rtos).rung_known).write(true);
            (&raw mut (*rtos).holding).write(false);
            (&raw mut (*rtos).hold_ns).write(0);
            (&raw mut (*rtos).ladder_cap_uv).write([0; point::RAILS]);
            (&raw mut (*rtos).stuck).write(false);
            (&raw mut (*rtos).pwm_cap_parameter).write(nv_rs_gp100_pmu_pwm_cap());
            (&raw mut (*rtos).perf).write(perf);
            (&raw mut (*rtos).plan).write(plan);
            (&raw mut (*rtos).plan_top_parameter).write(plan_top_parameter);
            (&raw mut (*rtos).outer_uv).write(outer_uv);
            (&raw mut (*rtos).sample_parameter).write(nv_rs_gp100_pmu_sample());
            // `samples` stays all zero, which is `HoldSamples::default()` (the allocation is
            // zeroed; writing a value this size would be a memcpy call through the GOT).
            (&raw mut (*rtos).samples_noted).write(false);
            (&raw mut (*rtos).ctrl_parameter).write(ctrl_parameter);
            (&raw mut (*rtos).ctrl).write(ctrl);
            (&raw mut (*rtos).ctrl_on).write(false);
            (&raw mut (*rtos).hub_parameter).write(settings.hub);
            (&raw mut (*rtos).hub_written).write(false);
            (&raw mut (*rtos).clock_limit).write(None);
            (&raw mut (*rtos).plan_rung).write(NO_RUNG);
            (&raw mut (*rtos).limit_blocked).write(None);
            (&raw mut (*rtos).limit_skipped).write(0);
            let idle_s = nv_rs_gp100_pmu_idle_s();
            let idle_after_ms = if plan.is_some() { gp100_idle::after_ms(idle_s) } else { 0 };
            (&raw mut (*rtos).idle_after_ms).write(idle_after_ms);
            (&raw mut (*rtos).idle_engines).write(NO_ENGINES);
            (&raw mut (*rtos).idle_watch).write(IdleWatch::NEW);
            (&raw mut (*rtos).idle_off_noted).write(false);
            (&raw mut (*rtos).wake_on_start).write(nv_rs_gp100_idle_wake_alloc() != 0);
            (&raw mut (*rtos).client_starts).write(0);
            (&raw mut (*rtos).start_watch).write(gp100_idle::StartWatch::NEW);
            (&raw mut (*rtos).start_looks).write(0);
            (&raw mut (*rtos).up_failures).write(gp100_app_clock::UpFailures::NONE);
            (&raw mut (*rtos).cap_on).write(plan.is_some() && nv_rs_gp100_pwr_cap() != 0);
            (&raw mut (*rtos).governor).write(gp100_power_cap::Governor::NEW);
            (&raw mut (*rtos).thermal).write(gp100_thermal::Ceiling::new(nv_rs_gp100_thermal_c()));
            let perfmon = gp100_replay::steps(settings.step)
                .is_none_or(|steps| steps.extra & gp100_replay::EXTRA_PERFMON != 0);
            (&raw mut (*rtos).util_on).write(plan.is_some() && !perfmon && nv_rs_gp100_util() != 0);
            (&raw mut (*rtos).util).write(gp100_util::Reader::NEW);
            // Field by field: `Pending` is larger than 64 bytes.
            (&raw mut (*rtos).pending.target).write(point::Point::default());
            (&raw mut (*rtos).pending.order).write(point::Order::VoltageFirst);
            (&raw mut (*rtos).pending.rung).write(0);
            (&raw mut (*rtos).pending.watch).write(move_watch::Watch::new(0, 0));
            (&raw mut (*rtos).pending.low).write(held_low::Low::NONE);
            (&raw mut (*rtos).pending.stage).write(held_low::Stage::NONE);
            (&raw mut (*rtos).watch_buffer).write(core::ptr::null_mut());
            (&raw mut (*rtos).watch_leg).write(LimitLeg {
                leg: Leg::Limit,
                from: 0,
                to: 0,
                ceiling: 0,
                limit: None,
                idle: false,
            });
            (&raw mut (*rtos).watch_started_ns).write(0);
            let (pmgr, options) = pmgr::start(pci, mode, settings.step, plan.is_some());
            (&raw mut (*rtos).pmgr).write(pmgr);
            (&raw mut (*rtos).pmgr_options).write(options);
            // `pmgr_head` stays all zero until the first SET (`pmgr_status_head`).
            (&raw mut (*rtos).pmgr_noted).write(0);
            (&raw mut (*rtos).pmgr_gets).write(0);
            (&raw mut (*rtos).pmgr_last_mw).write(None);
            (&raw mut (*rtos).i2c).write(core::ptr::null_mut());
            let i2c = if mode == 4 {
                crate::gp100_pmu_i2c::Session::open(pci)
            } else {
                core::ptr::null_mut()
            };
            (&raw mut (*rtos).i2c).write(i2c);
        }
        Ok(Self(storage))
    }

    pub(crate) fn get(&mut self) -> &mut Rtos {
        unsafe { &mut *self.0.as_ptr() }
    }
}

impl Rtos {

    fn reached(&mut self, phase: u32) {
        self.phase = phase;
        note(self.pci, note::PHASE, phase);
    }

    fn fail(&self, phase: u32, error: i32) -> i32 {
        note(self.pci, note::FAILED_PHASE, phase);
        note(self.pci, note::ERROR, error as u32);
        error
    }

    /// Phase 2, before the ACR: snapshot, cap, the no-op write proof, a cleared surface holding
    /// its own address at +0x10600 (as GP107's start stores it).
    #[inline(never)]
    pub(crate) fn arm(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let pci = self.pci;
        let snapshot = read_pwm(aperture.guard).map_err(|e| self.fail(2, e))?;
        for word in snapshot.0 {
            note(pci, note::PWM_SNAPSHOT, word);
        }
        // The GPIO-VID regulator: the seven line registers, read only.
        let mut lines = [0u32; 7];
        for (line, register) in lines.iter_mut().zip(gp100_guard::VID_LINES) {
            *line = aperture.guard.read(register).map_err(|e| self.fail(2, e))?;
            note(pci, note::VID_SNAPSHOT, *line);
        }
        let code = gp100_guard::vid_code(&lines);
        let mut floor = gp100_guard::vid_floor(self.vid_floor_parameter, code.unwrap_or(0));
        let ladder_step = gp100_replay::steps(self.step)
            .is_some_and(|steps| steps.point == gp100_replay::LADDER_POINT);
        let period = snapshot.0[2];
        if let (4, true, Some(plan)) = (self.mode, ladder_step, self.plan) {
            // Stage 3.7: the window from the plan's top target (the parameters only tighten).
            let boot_uv = [
                code.map_or(0, gp100_guard::vid_microvolts),
                gp100_guard::pwm_microvolts(snapshot.duty1(), period),
            ];
            (self.cap, floor) = if self.ctrl == Some(Ctrl::On) {
                // Controllers-on mode: NVIDIA's maximum under load on both regulators.
                let (pwm, vid) = (self.pwm_cap_parameter, self.vid_floor_parameter);
                ladder::ctrl_window(period, pwm, vid)
            } else {
                ladder::plan_window(
                    &plan,
                    boot_uv,
                    period,
                    self.pwm_cap_parameter,
                    self.vid_floor_parameter,
                )
            };
        }
        if self.outer_uv != 0 {
            // Every mode: never past NVIDIA's own regulator maximum on this card.
            (self.cap, floor) = ladder::within_outer(self.cap, floor, self.outer_uv, period, 0, 0);
        }
        note(pci, note::DUTY_CAP, self.cap);
        if snapshot.duty1() > self.cap {
            note(pci, note::NOOP_BEFORE, 0x100);
            return Err(self.fail(2, -1));
        }
        note(pci, note::VID_SNAPSHOT, code.unwrap_or(u32::MAX));
        note(pci, note::VID_FLOOR, floor);
        note(pci, note::VID_FLOOR, self.vid_floor_parameter);
        if let Err(refusal) = self.window.rails(&snapshot, self.cap, &lines, floor) {
            note(pci, note::RAILS_REFUSED, refusal as u32);
            return Err(self.fail(2, -1));
        }
        if self.mode == 4 && ladder_step {
            // Stage 3.6: the window is the caps in force as given (`gp100_pmu_pwm_cap` and
            // `gp100_pmu_vid_floor`: the top rung's targets), not tightened, and the PWM duty
            // may rise up to the cap (`DUTY_ROSE` lifted; above the cap still trips).
            let rise = self.cap.saturating_sub(snapshot.duty1());
            self.window.allow_duty_rise(rise);
            note(pci, note::REPLAY_TIGHT, self.cap);
            note(pci, note::REPLAY_TIGHT, floor);
            note(pci, note::POINT_STEP, rise);
        } else if self.mode == 4 {
            // Stage 3: at most one step above the voltage at arm on either regulator, never
            // looser than the caps in force (the per-card table or the module parameters).
            let (cap, tight_floor) = gp100_replay::tight_limits(
                snapshot.duty1(),
                self.cap,
                self.window.vid_code(),
                floor,
            );
            self.window.set_pwm_cap(cap);
            self.window.set_vid_floor(tight_floor);
            note(pci, note::REPLAY_TIGHT, cap);
            note(pci, note::REPLAY_TIGHT, tight_floor);
            // Step 3.4c: exactly the requested step on the PWM side too (the GPIO-VID side is
            // the floor above, from `gp100_pmu_vid_floor`).
            let sub =
                gp100_replay::steps(self.step).and_then(|steps| SubStep::from_u8(steps.point));
            if let Some(sub) = sub {
                let rise = sub.duty_rise();
                if rise > 0 {
                    self.window.allow_duty_rise(rise);
                }
                note(pci, note::POINT_STEP, rise);
            }
        }
        self.snapshot = Some(snapshot);
        self.way_back = WayBack::new(self.window.boot());
        let mask = self.noop(aperture.guard).map_err(|e| self.fail(2, e))?;
        note(pci, note::NOOP_BEFORE, mask);
        self.check(aperture.guard, 2)?;
        let end = self.surface + u64::from(SURFACE_BYTES).div_ceil(PAGE) * PAGE;
        for address in (self.surface..end).step_by(4) {
            aperture.write(address, 0).map_err(|e| self.fail(2, e))?;
        }
        let at = self.surface + SURFACE_ADDRESS_OFFSET;
        aperture
            .write(at, self.surface as u32)
            .and_then(|()| aperture.write(at + 4, (self.surface >> 32) as u32))
            .map_err(|e| self.fail(2, e))?;
        self.reached(2);
        Ok(())
    }

    /// Writes each PWM register with the value just read and returns the readback mismatch mask.
    fn noop(&self, guard: &mut LockedGpuRegisters) -> Result<u32, i32> {
        let before = read_pwm(guard)?;
        let writes = gp100_rtos::noop_writes(&before, self.cap).ok_or(-1)?;
        for (register, value) in writes {
            guard.write(register, value)?;
        }
        let after = read_pwm(guard)?;
        Ok(gp100_rtos::noop_mismatch(&before, &after))
    }

    /// One watchdog check. A latched guard fails it (the guard already stopped the PMU and
    /// restored the PWM, or found the PMU halted). On an in-line trip: stop the PMU, put the
    /// kept setting back, note, fail.
    pub(crate) fn check(&mut self, guard: &mut LockedGpuRegisters, phase: u32) -> Result<(), i32> {
        let latched = self.latched | self.latch().latched();
        if latched != 0 {
            if self.latched == 0 {
                self.latched = latched;
                note(self.pci, note::GUARD_LATCH, latched);
                note(self.pci, note::GUARD_LATCH, phase);
                self.pmgr_halted(guard, latched, phase);
                if latched & gp100_guard::state::TRIPPED != 0 {
                    // The guard stopped the PMU and restored both regulators in its callback.
                    // Retire it (it no longer runs) and restore once more from here: this
                    // undoes any write process context made between the guard's restore and
                    // now (the phase 10 no-op write could put back a value it read before).
                    self.retire_guard();
                    self.restore_rails(guard);
                }
            }
            return Err(self.fail(phase, -5));
        }
        if self.snapshot.is_none() {
            return Ok(());
        }
        let now = read_rails(guard, &self.window).map_err(|e| self.fail(phase, e))?;
        match self.window.check(&now[..self.window.watched().len()]) {
            None => Ok(()),
            Some(breach) => Err(self.trip(guard, phase, breach, &now)),
        }
    }

    #[inline(never)]
    fn trip(
        &mut self,
        guard: &mut LockedGpuRegisters,
        phase: u32,
        breach: Breach,
        now: &Readings,
    ) -> i32 {
        let pci = self.pci;
        note(pci, note::TRIP, (phase << 8) | breach.code);
        self.pmgr_halted(guard, gp100_guard::state::TRIPPED, phase);
        for &word in &now[..self.window.watched().len()] {
            note(pci, note::TRIP, word);
        }
        // Stop the PMU first so nothing drives the PWM while it is restored (the guard first, so
        // its callback cannot run during this reset).
        self.retire_guard();
        let _ = reset_pmu(guard);
        self.running = false;
        self.restore_rails(guard);
        self.fail(phase, -5)
    }

    fn latch(&self) -> Latch {
        self.guard.as_ref().map_or(Latch::NONE, Guard::latch)
    }

    /// Stops the guard (joins its callback) and notes what it saw. Before every planned PMU
    /// reset, so the guard and process context never reset the PMU at the same time.
    /// Returns the guard's final latch bits (0 when there was none).
    fn retire_guard(&mut self) -> u32 {
        self.guard
            .take()
            .map_or(0, |guard| guard.retire() & gp100_guard::state::LATCHED)
    }

    /// Phase 7: the always-on guard, right after the CPU start. A guard that cannot start fails
    /// the start (rollback resets the PMU).
    #[inline(never)]
    fn start_guard(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        if self.snapshot.is_none() {
            return Err(-5);
        }
        let lease = guard.lease()?;
        let started = Guard::start(
            lease,
            self.pci,
            &self.window,
            self.guard_test,
            self.guard_test_rail,
            // Stage 3 policy: a halted PMU is a full trip (both regulators restored).
            self.mode == 4,
            // The slow pace at the idle point only exists with idle clocks under the plan.
            if self.plan.is_some() && self.idle_after_ms > 0 {
                unsafe { nv_rs_gp100_pmu_guard_idle_ms() }
            } else {
                0
            },
        )?;
        self.guard = Some(started);
        Ok(())
    }

    /// A trip's restore, the PMU already stopped: both regulators to the kept setting.
    fn restore_rails(&self, guard: &mut LockedGpuRegisters) {
        self.restore_rails_to(guard, self.way_back.setting());
    }

    /// Both regulators to `to` (`gp100_guard::restore`), the PMU already stopped.
    fn restore_rails_to(&self, guard: &mut LockedGpuRegisters, to: Setting) {
        if self.snapshot.is_none() {
            return;
        }
        let restored = gp100_guard::restore(guard, &self.window, to);
        let pci = self.pci;
        note(pci, note::RESTORE, if restored.back() { 1 } else { 2 });
        note(pci, note::RESTORE_DETAIL, u32::from(restored.vid_first));
        note(pci, note::RESTORE_DETAIL, restored.failed);
        note(pci, note::RESTORE_DETAIL, restored.verify);
        note(
            pci,
            note::RESTORE_DETAIL,
            restored.pins | (u32::from(restored.triggered) << 8) | (restored.pins_after << 16),
        );
        note(pci, note::RESTORE_DETAIL, to.word());
    }

    /// `next` becomes what a trip and the teardown put back. The guard's callback learns it
    /// first; a trip before that is seen by `check` and goes back to the old one.
    fn keep(&mut self, guard: &mut LockedGpuRegisters, next: WayBack) -> Result<(), i32> {
        if let Some(watch) = &self.guard {
            watch.keep(next.setting());
        }
        self.check(guard, 15)?;
        self.way_back = next;
        Ok(())
    }

    /// Between the voltage request of a move to `target` and its clock request: waits until
    /// both regulators read back at its voltages (`RAILS_MS` at most, the guard checked on every
    /// pass) and keeps them as the way back. False: they are not there (`RAILS_LATE`), the
    /// clock request must not be sent.
    #[inline(never)]
    fn rails_before_clocks(
        &mut self,
        aperture: &mut Aperture<'_>,
        target: &point::Point,
    ) -> Result<bool, i32> {
        let started = LinuxClock.monotonic_ns();
        loop {
            let now = read_rails(aperture.guard, &self.window).map_err(|e| self.fail(15, e))?;
            let now = &now[..self.window.watched().len()];
            if let Some(next) = self.way_back.clocks_next(&self.window, now, target) {
                self.keep(aperture.guard, next)?;
                return Ok(true);
            }
            if elapsed_ms(started) >= gp100_way_back::RAILS_MS {
                break;
            }
            self.dwell(aperture, 1)?;
        }
        let host = host_rails(aperture.guard).map_err(|e| self.fail(15, e))?;
        let want = target.rails.map(|rail| rail.target_uv);
        for value in [want[0], want[1], host[0], host[1]] {
            note(self.pci, note::RAILS_LATE, value);
        }
        Ok(false)
    }

    /// Phases 4 to 10, right after the HS ACR halted with MAILBOX0 0 and WPR1 matched (phase 3):
    /// check the PMU is light-secure, keep or restore the instance binding, write the argument
    /// block and BOOTVEC, start the CPU, watch the PWM (1 to 4 ms apart) for two seconds while
    /// waiting for the first message, then the no-op write proof again. No command is sent.
    #[inline(never)]
    pub(crate) fn start(&mut self, aperture: &mut Aperture<'_>, instance: u64) -> Result<(), i32> {
        self.reached(3);
        self.check(aperture.guard, 3)?;
        self.light_secure(aperture.guard)?;
        self.bind(aperture.guard, instance)?;
        self.write_arguments(aperture.guard)?;
        let pci = self.pci;
        let guard = &mut *aperture.guard;
        let before = guard.read(PMU + 0x104).map_err(|e| self.fail(7, e))?;
        note(pci, note::BOOTVEC_BEFORE, before);
        guard
            .write(PMU + 0x104, self.boot_vector)
            .map_err(|e| self.fail(7, e))?;
        note(pci, note::BOOTVEC_WRITTEN, self.boot_vector);
        self.running = true;
        start_falcon(guard, PMU).map_err(|e| self.fail(7, e))?;
        self.start_guard(aperture.guard).map_err(|e| self.fail(7, e))?;
        self.reached(7);
        let framing = self.watch(aperture)?;
        self.first_message(aperture, framing)?;
        self.reached(9);
        let mask = self.noop(aperture.guard).map_err(|e| self.fail(10, e))?;
        note(pci, note::NOOP_AFTER, mask);
        self.check(aperture.guard, 10)?;
        self.reached(10);
        Ok(())
    }

    fn light_secure(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let sctl = guard.read(PMU + 0x240).map_err(|e| self.fail(4, e))?;
        let cpuctl = guard.read(PMU + 0x100).map_err(|e| self.fail(4, e))?;
        note(self.pci, note::SCTL_AFTER_ACR, sctl);
        note(self.pci, note::CPUCTL_AFTER_ACR, cpuctl);
        // Light-secure (SCTL[1:0] = 1, the test GP107 applies to SEC2) and halted.
        if sctl & 3 != 1 || cpuctl & 0x10 == 0 {
            return Err(self.fail(4, -5));
        }
        self.reached(4);
        Ok(())
    }

    /// The PMU was bound before the ACR to the instance that also maps the surface. Keep that
    /// binding when 0x10a480 still names it; otherwise bind again (Nouveau gm200 sequence). The
    /// transfer indices (physical framebuffer, virtual, three system-memory forms) are rewritten
    /// only when they no longer hold 4, 0, 4, 5, 6.
    fn bind(&mut self, guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
        let pci = self.pci;
        let word = guard.read(PMU + 0x480).map_err(|e| self.fail(5, e))?;
        note(pci, note::INSTANCE_AFTER_ACR, word);
        let mut action = 0;
        let expected = (1 << 30) | (instance >> 12) as u32;
        if word & 0x4fff_ffff != expected {
            bind_pmu_instance(guard, instance).map_err(|e| self.fail(5, e))?;
            action |= 1;
        }
        let indices = [4, 0, 4, 5, 6];
        let mut held = true;
        for (index, value) in indices.iter().enumerate() {
            held &= guard.read(PMU + 0xe00 + 4 * index as u32).map_err(|e| self.fail(5, e))?
                == *value;
        }
        if !held {
            for (index, value) in indices.iter().enumerate() {
                guard
                    .write(PMU + 0xe00 + 4 * index as u32, *value)
                    .map_err(|e| self.fail(5, e))?;
            }
            action |= 2;
        }
        note(pci, note::BIND_ACTION, action);
        self.reached(5);
        Ok(())
    }

    /// The 0x30-byte 580 argument block at the end of DMEM, through DMEMC with the protected
    /// bit when it lies above the DMEM boundary (0x10a268), as `pmu_ls_start` writes it.
    fn write_arguments(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let pci = self.pci;
        let mux = guard.read(pmu_level::CLOCK_MUX).map_err(|e| self.fail(6, e))?;
        note(pci, note::CLOCK, mux);
        let khz = match pmu_level::clock_domain_13_khz(&mut ReadOnly(guard), false, false) {
            Ok(Ok(khz)) => khz,
            _ => 0,
        };
        note(pci, note::CLOCK, khz);
        if khz == 0 {
            return Err(self.fail(6, -5));
        }
        let fuse = guard.read(FUSE_C04).map_err(|e| self.fail(6, e))?;
        let hwcfg = guard.read(PMU + 0x108).map_err(|e| self.fail(6, e))?;
        let offset = gp100_rtos::argument_offset(hwcfg);
        note(pci, note::ARGUMENTS, offset);
        let bytes = gp100_rtos::arguments(khz, SURFACE_VA, SURFACE_BYTES, fuse);
        let boundary = guard.read(PMU + 0x268).map_err(|e| self.fail(6, e))? << 8;
        let protected = offset.wrapping_add(bytes.len() as u32) > boundary;
        let mode = if protected { 1 << 28 } else { 0 };
        let result = (|| {
            guard.write(PMU + 0x1c0, (offset & 0xffff) | (1 << 24) | mode)?;
            for word in bytes.as_chunks::<4>().0 {
                guard.write(PMU + 0x1c4, u32::from_le_bytes(*word))?;
                if protected {
                    guard.read(PMU + 0x1c0)?;
                }
            }
            guard.write(PMU + 0x1c0, (offset & 0xffff) | (1 << 25))?;
            let mut differ = 0u32;
            let mut all_ones = true;
            for word in bytes.as_chunks::<4>().0 {
                let value = guard.read(PMU + 0x1c4)?;
                all_ones &= value == u32::MAX || value & 0xfff0_0000 == 0xbad0_0000;
                differ += u32::from(value != u32::from_le_bytes(*word));
            }
            Ok(if all_ones { u32::MAX } else { differ })
        })();
        let differ = result.map_err(|e| self.fail(6, e))?;
        note(pci, note::ARGUMENT_READBACK, differ);
        self.reached(6);
        Ok(())
    }

    /// Two seconds from the CPU start: one PWM check per pass, each pass a 1 ms busy wait plus a
    /// scheduler yield (`nv_rs_os_schedule_tick`), so the cadence follows the kernel tick: card run
    /// 2 made 665 checks with a longest gap of 4.0 ms (HZ 250), inside the 10 ms requirement. The
    /// message queue positions and the surface's first message slot are polled until something
    /// arrives.
    #[inline(never)]
    fn watch(&mut self, aperture: &mut Aperture<'_>) -> Result<Framing, i32> {
        let pci = self.pci;
        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        let mut last = start;
        let mut gap = 0u64;
        let mut checks = 0u32;
        let mut framing = None;
        let mut slot = [0u8; pmu_fbq::INIT_MESSAGE_BYTES];
        loop {
            let now = clock.monotonic_ns();
            gap = gap.max(now.wrapping_sub(last));
            last = now;
            checks += 1;
            if let Err(error) = self.check(aperture.guard, 8) {
                note(pci, note::WATCH, checks);
                note(pci, note::WATCH, (gap / 1000) as u32);
                return Err(error);
            }
            if framing.is_none() {
                let head = aperture.guard.read(MSGQ_HEAD).map_err(|e| self.fail(8, e))?;
                let tail = aperture.guard.read(MSGQ_TAIL).map_err(|e| self.fail(8, e))?;
                let first = aperture
                    .read(self.surface + u64::from(pmu_fbq::MSGQ_OFFSET))
                    .map_err(|e| self.fail(8, e))?;
                if head != tail || first != 0 {
                    self.read_slot(aperture, &mut slot)?;
                    let decided = gp100_rtos::classify(head, tail, &slot);
                    note(pci, note::INIT_MS, (now.wrapping_sub(start) / 1_000_000) as u32);
                    note(pci, note::FRAMING, decided.code());
                    note(pci, note::QUEUE, head);
                    note(pci, note::QUEUE, tail);
                    framing = Some(decided);
                }
            }
            if now.wrapping_sub(start) >= WATCH_NS {
                break;
            }
            unsafe {
                nv_rs_os_busy_us(1000);
                nv_rs_os_schedule_tick();
            }
        }
        note(pci, note::WATCH, checks);
        note(pci, note::WATCH, (gap / 1000) as u32);
        let guard = &mut *aperture.guard;
        for register in [PMU + 0x100, PMU + 0x040, PMU + 0x044, IRQSTAT] {
            note(pci, note::AFTER_START, guard.read(register).unwrap_or(u32::MAX));
        }
        Ok(framing.unwrap_or_else(|| {
            note(pci, note::INIT_MS, u32::MAX);
            note(pci, note::FRAMING, Framing::None.code());
            Framing::None
        }))
    }

    fn read_slot(
        &self,
        aperture: &mut Aperture<'_>,
        slot: &mut [u8; pmu_fbq::INIT_MESSAGE_BYTES],
    ) -> Result<(), i32> {
        let base = self.surface + u64::from(pmu_fbq::MSGQ_OFFSET);
        for (index, chunk) in slot.chunks_exact_mut(4).enumerate() {
            let word = aperture.read(base + 4 * index as u64)?;
            chunk.copy_from_slice(&word.to_le_bytes());
        }
        Ok(())
    }

    /// Phase 8: an FBQ INIT with firmware status 0 passes. Every other outcome is dumped and
    /// fails the load (the RTOS is stopped by the rollback).
    #[inline(never)]
    fn first_message(&mut self, aperture: &mut Aperture<'_>, framing: Framing) -> Result<(), i32> {
        let pci = self.pci;
        match framing {
            Framing::Fbq(message) => {
                note(
                    pci,
                    note::INIT,
                    u32::from(message.status) | u32::from(message.falcon_value) << 16,
                );
                note(
                    pci,
                    note::INIT_MEMORY,
                    u32::from(message.memory_offset) << 16 | u32::from(message.memory_bytes),
                );
                let base = self.surface + u64::from(pmu_fbq::MSGQ_OFFSET);
                for index in 0..16 {
                    let word = aperture.read(base + 4 * index).unwrap_or(u32::MAX);
                    note(pci, note::DUMP, word);
                }
                for field in pmu_fbq::BUILD_FIELDS {
                    for index in 0..4 {
                        let address = self.surface + u64::from(field) + 4 * index;
                        note(pci, note::DUMP, aperture.read(address).unwrap_or(u32::MAX));
                    }
                }
                // Acknowledge the message interrupt (Nouveau gt215_pmu_intr clears 0x40 the same
                // way); the queue tail is left where the PMU put it.
                let guard = &mut *aperture.guard;
                if guard.read(IRQSTAT).map_err(|e| self.fail(8, e))? & IRQ_SWGEN0 != 0 {
                    guard
                        .write(PMU + 0x004, IRQ_SWGEN0)
                        .map_err(|e| self.fail(8, e))?;
                }
                if message.status != 0 {
                    return Err(self.fail(8, -5));
                }
                self.reached(8);
                Ok(())
            }
            Framing::Dmem { tail, .. } => {
                let guard = &mut *aperture.guard;
                let _ = guard.write(PMU + 0x1c0, (tail & 0xfffc) | (1 << 25));
                for _ in 0..16 {
                    note(pci, note::DUMP, guard.read(PMU + 0x1c4).unwrap_or(u32::MAX));
                }
                Err(self.fail(8, -71))
            }
            Framing::Unknown { .. } => {
                let base = self.surface + u64::from(pmu_fbq::MSGQ_OFFSET);
                for index in 0..16 {
                    note(pci, note::DUMP, aperture.read(base + 4 * index).unwrap_or(u32::MAX));
                }
                Err(self.fail(8, -71))
            }
            Framing::None => Err(self.fail(8, -110)),
        }
    }

    /// Mode 2, after phase 10 and before the host starts FECS/GPCCS: the FBQ transport takes the
    /// INIT the watch left in the queue (its tail was not moved), then the RTOS's ACR unit gets
    /// the region request (region 1, offset 0) and a bootstrap request with reset for FECS and
    /// then GPCCS, exactly as `gp107_pmu` sends them to GP107's 580 PMU (Nouveau's model when an
    /// LS RTOS owns the WPR: gf100_gr_init_ctxctl_ext -> nvkm_acr_bootstrap_falcons ->
    /// gm20b_pmu_acr_bootstrap_falcon). The PWM is checked at every wait pass of every request
    /// and after each one. No other command is sent. A failure fails stage 10 (rollback stops the
    /// RTOS as usual).
    #[inline(never)]
    pub(crate) fn bootstrap_graphics(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        if self.mode < 2 {
            return Ok(());
        }
        if self.snapshot.is_none() {
            return Err(self.fail(11, -5));
        }
        // The pace is fast this early (no idle arrival yet); proven anyway before the requests.
        if let Err(error) = self.pace_fast() {
            return Err(self.fail(11, error));
        }
        let pci = self.pci;
        let mut local: *mut pmu_fbq::Transport = core::ptr::null_mut();
        let transport: &mut pmu_fbq::Transport = if self.mode >= 3 {
            let pointer = self.allocate_transport().map_err(|error| self.fail(11, error))?;
            // The heap transport lives as long as the storage; nothing else refers to it.
            unsafe { &mut *pointer }
        } else {
            // The transport is too large for the kernel stack (check_kernel_module.py);
            // keep the mode-2 copy on the heap and free it when the requests are done.
            let bytes = core::mem::size_of::<pmu_fbq::Transport>();
            let pointer = unsafe { nv_rs_rom_buffer_alloc(bytes) }.cast::<pmu_fbq::Transport>();
            if pointer.is_null() {
                return Err(self.fail(11, -12));
            }
            let value = core::mem::ManuallyDrop::new(pmu_fbq::Transport::for_gp107());
            unsafe {
                nv_rs_copy_owned(
                    pointer.cast(),
                    (&*value as *const pmu_fbq::Transport).cast(),
                    bytes,
                );
            }
            local = pointer;
            unsafe { &mut *pointer }
        };
        let latch = self.latch();
        let mut io = FbqIo {
            aperture,
            surface: self.surface,
            pci,
            window: &raw const self.window,
            tripped: None,
            latch,
            clock: LinuxClock,
        };
        let result = Self::requests(&mut io, transport);
        if let Some(guard) = self.guard.as_ref() {
            guard.request_done();
        }
        if self.mode == 2 || result.is_err() || io.tripped.is_some() {
            transport.shut_down();
        }
        if !local.is_null() {
            unsafe { nv_rs_rom_buffer_free(local.cast()) };
        }
        let tripped = io.tripped;
        let guard = &mut *io.aperture.guard;
        if let Some((breach, now)) = tripped {
            return Err(self.trip(guard, 11, breach, &now));
        }
        for register in [0x40_9240, 0x41_a240] {
            note(pci, note::GRAPHICS_SCTL, guard.read(register).unwrap_or(u32::MAX));
        }
        if let Err(error) = result {
            return Err(self.fail(11, error));
        }
        self.check(guard, 11)
    }

    fn requests(io: &mut FbqIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), i32> {
        let pci = io.pci;
        let outcome = |result: Result<NvStatus, NvStatus>| match result {
            Ok(status) => (status.0, status),
            Err(status) => (0x1_0000 | status.0, IO_ERROR),
        };
        let accept = |status: NvStatus| match status {
            NvStatus::OK => Ok(()),
            pmu_fbq::TIMEOUT => Err(-110),
            _ => Err(-5),
        };
        let (value, status) = outcome(transport.receive_init(io));
        note(pci, note::TRANSPORT_INIT, value);
        accept(status)?;
        io.check()?;
        let (value, status) = outcome(transport.register_region(io, (1, 0)));
        note(pci, note::REGION, value);
        accept(status)?;
        io.check()?;
        for falcon in [pmu_fbq::FALCON_FECS, pmu_fbq::FALCON_GPCCS] {
            let mut request = pmu_fbq::bootstrap_request(falcon, true);
            let (value, status) = outcome(transport.execute(io, &mut request));
            note(pci, note::BOOTSTRAP, value);
            accept(status)?;
            io.check()?;
        }
        Ok(())
    }

    /// Mode 3: the heap FBQ transport (constructed on the stack and copied, as `gp107_pmu` keeps
    /// its session, so no value of its size is moved by compiler-generated copies).
    fn allocate_transport(&mut self) -> Result<*mut pmu_fbq::Transport, i32> {
        if !self.transport.is_null() {
            return Ok(self.transport);
        }
        let bytes = core::mem::size_of::<pmu_fbq::Transport>();
        let storage = unsafe { nv_rs_rom_buffer_alloc(bytes) }.cast::<pmu_fbq::Transport>();
        if storage.is_null() {
            return Err(-12);
        }
        let value = core::mem::ManuallyDrop::new(pmu_fbq::Transport::for_gp107());
        unsafe {
            nv_rs_copy_owned(
                storage.cast(),
                (&*value as *const pmu_fbq::Transport).cast(),
                bytes,
            );
        }
        // The requests of this session set the core voltage and the clocks. After a reply that
        // did not arrive the transport takes nothing more (`has_failed`): the queries, the
        // moves, the hold's ticks and the walk down at teardown all stop on that.
        unsafe { &mut *storage }.stop_after_lost_reply();
        self.transport = storage;
        Ok(storage)
    }

    /// Mode 3 (stage 2), after phase 11 (graphics up, golden context and self-test passed) and
    /// before the runtime goes on: read-only queries on the transport the bootstrap left ready.
    /// Done here rather than before the FECS start so a query problem cannot be mistaken for a
    /// graphics problem, and while nothing else uses the PMU or its surface.
    ///
    /// The queries and their order come from `gp100_pmu_query` (`gp100_rtos::query_plan`;
    /// default: the copy-outs, then the rail reads):
    /// - layout probe: note what the PMU already wrote into the surface, fill the rest (outside
    ///   the queues and 0x10600..0x10644) with 0xa5a5a5a5, then one board-object group copy-out
    ///   (`+0x11 = 1`, low-priority queue, GP107's scratch size) per class, each followed by a
    ///   scan that notes and re-patterns the changed words;
    /// - VOLT_RAIL_GET_VOLTAGE (unit 0x0e, function 4) for rail 0 or 1, before any SET.
    ///
    /// After a timeout or transport refusal the registers that tell a halted PMU from an
    /// ignored request are noted (`diagnose`).
    ///
    /// Nothing that sets or loads PMU state is sent. Refusals and timeouts are noted and end
    /// the queries without failing the bring-up; only a watchdog trip (or a register failure)
    /// fails it. The transport is shut down at the end either way.
    #[inline(never)]
    pub(crate) fn query_board(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        if self.mode != 3 {
            return Ok(());
        }
        if self.snapshot.is_none() || self.transport.is_null() {
            return Ok(());
        }
        let transport = unsafe { &mut *self.transport };
        if !transport.is_ready() {
            note(self.pci, note::QUERY_SUMMARY, 0);
            return Ok(());
        }
        let mut summary = Summary::default();
        let result = self.queries(aperture, transport, &mut summary);
        transport.shut_down();
        for value in [summary.sent, summary.refused, u32::from(summary.stopped)] {
            note(self.pci, note::QUERY_SUMMARY, value);
        }
        match result {
            Ok(()) => {
                self.check(aperture.guard, 14)?;
                self.reached(14);
                Ok(())
            }
            Err(error) => Err(error),
        }
    }

    /// The plan of `gp100_pmu_query` in order. The surface is noted and filled before the first
    /// copy-out only. A timeout or transport refusal ends the plan: the transport is then failed
    /// by design (it gives up the sequence and leaves the PMU's command memory allocated, as
    /// the original does), and a late reply would carry a sequence it no longer expects. One
    /// query per load (`gp100_pmu_query=1..15`) tests each on a fresh PMU instead.
    #[inline(never)]
    fn queries(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        summary: &mut Summary,
    ) -> Result<(), i32> {
        let mut plan = [gp100_rtos::Query::Rail(0); gp100_rtos::PLAN_MAX];
        let length = gp100_rtos::query_plan(self.query, &mut plan);
        note(self.pci, note::QUERY_SELECT, self.query);
        note(self.pci, note::QUERY_SELECT, length.map_or(u32::MAX, |n| n as u32));
        let Some(length) = length else {
            return Ok(());
        };
        let mut boot = gp100_rtos::Ranges::default();
        let mut filled = false;
        for &query in plan[..length].iter() {
            match query {
                gp100_rtos::Query::Rail(rail) => {
                    note(self.pci, note::QUERY, 14 + u32::from(rail));
                    let mut request = pmu_volt::build_volt_rail_get_voltage_rpc(rail);
                    let result =
                        self.query(aperture, transport, &mut request, 0, summary)?;
                    note(self.pci, note::VOLTAGE, u32::from(rail));
                    note(self.pci, note::VOLTAGE, result);
                    for offset in [0x10, 0x14] {
                        note(self.pci, note::VOLTAGE, word_at(&request, offset));
                    }
                }
                gp100_rtos::Query::CopyOut(index) => {
                    if !filled {
                        if !self.prepare_surface(aperture, &mut boot)? {
                            return Ok(());
                        }
                        filled = true;
                    }
                    note(self.pci, note::QUERY, 1 + u32::from(index));
                    self.copy_out(aperture, transport, index, &boot, summary)?;
                }
            }
            if summary.stopped {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Notes what the PMU already wrote into the surface and fills the rest with the pattern.
    /// False when the PMU wrote more separate areas than can be skipped (no copy-out then).
    #[inline(never)]
    fn prepare_surface(
        &mut self,
        aperture: &mut Aperture<'_>,
        boot: &mut gp100_rtos::Ranges,
    ) -> Result<bool, i32> {
        self.scan(aperture, Scan::Boot, boot, &gp100_rtos::Ranges::default())?;
        note(self.pci, note::BOOT_AREAS, boot.count);
        note(self.pci, note::BOOT_AREAS, boot.bytes);
        for (offset, bytes) in boot.stored() {
            note(self.pci, note::BOOT_AREAS, *offset);
            note(self.pci, note::BOOT_AREAS, *bytes);
        }
        if boot.count as usize > boot.list.len() {
            return Ok(false);
        }
        let mut filled = gp100_rtos::Ranges::default();
        let started = LinuxClock.monotonic_ns();
        self.scan(aperture, Scan::Fill, &mut filled, boot)?;
        note(self.pci, note::FILL, filled.bytes / 4);
        note(self.pci, note::FILL, elapsed_ms(started));
        Ok(true)
    }

    /// One copy-out (`+0x11 = 1`) and the scan after it.
    #[inline(never)]
    fn copy_out(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        index: u8,
        boot: &gp100_rtos::Ranges,
        summary: &mut Summary,
    ) -> Result<(), i32> {
        let (unit, class, scratch) = gp100_rtos::COPY_OUTS[usize::from(index)];
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(class);
        request[1] = unit;
        request[0x11] = 1;
        let status = self.query(aperture, transport, &mut request, scratch, summary)?;
        note(self.pci, note::GROUP, u32::from(unit) << 8 | u32::from(class));
        note(self.pci, note::GROUP_STATUS, status);
        let mut changed = gp100_rtos::Ranges::default();
        let started = LinuxClock.monotonic_ns();
        self.scan(aperture, Scan::Changed, &mut changed, boot)?;
        note(self.pci, note::GROUP_CHANGED, changed.count);
        note(self.pci, note::GROUP_CHANGED, changed.bytes);
        for (offset, bytes) in changed.stored().iter().take(4) {
            note(self.pci, note::GROUP_RANGE, *offset);
            note(self.pci, note::GROUP_RANGE, *bytes);
        }
        note(self.pci, note::SCAN_MS, elapsed_ms(started));
        Ok(())
    }

    /// After a timeout or transport refusal: enough to tell a halted PMU from an ignored or
    /// unread request, or from a reply the transport left in the queue. Reads only, except the
    /// trace index Nouveau's gm200_flcn_tracepc also writes to walk the PC trace.
    #[inline(never)]
    fn diagnose(
        &self,
        aperture: &mut Aperture<'_>,
        transport: &pmu_fbq::Transport,
        before: &[u32; 6],
    ) {
        let pci = self.pci;
        let guard = &mut *aperture.guard;
        for word in before {
            note(pci, note::QUEUES_BEFORE, *word);
        }
        let after = read_queues(guard);
        for word in after {
            note(pci, note::QUEUES_AFTER, word);
        }
        let mut falcon = [0u32; 7];
        for (value, offset) in falcon
            .iter_mut()
            .zip([0x100, 0x240, 0x040, 0x044, 0x008, 0x018, 0x01c])
        {
            *value = guard.read(PMU + offset).unwrap_or(u32::MAX);
            note(pci, note::FALCON, *value);
        }
        let index = guard.read(PMU + 0x148).unwrap_or(0);
        note(pci, note::TRACE, index);
        for entry in 0..((index >> 16) & 0xff).min(8) {
            let _ = guard.write(PMU + 0x148, entry);
            note(pci, note::TRACE, guard.read(PMU + 0x14c).unwrap_or(u32::MAX));
        }
        for value in [
            transport.rejected_messages,
            transport.irregular_messages,
            transport.statistics.count as u32,
            u32::from(transport.has_failed()),
        ] {
            note(pci, note::TRANSPORT, value);
        }
        let verdict = gp100_rtos::verdict(
            falcon[0],
            falcon[4],
            (after[2], after[3]),
            (after[4], after[5]),
        );
        if after[4] != after[5] && after[5] < pmu_fbq::ELEMENTS {
            let slot = self.surface
                + u64::from(pmu_fbq::MSGQ_OFFSET + after[5] * pmu_fbq::MESSAGE_ELEMENT);
            for index in 0..16 {
                note(pci, note::MSGQ_PEEK, aperture.read(slot + 4 * index).unwrap_or(u32::MAX));
            }
        }
        note(pci, note::VERDICT, verdict as u32);
        self.diagnose_halt(aperture);
    }

    /// The halt evidence of a diagnosis (`note::HALT_*`): after a guard trip, the MSGQ element
    /// at the tail the guard read before it (the guard notes its own dump at retire); with the
    /// PMU still enabled, a full dump read now. Heap buffer: the stack stays as it was.
    #[inline(never)]
    fn diagnose_halt(&self, aperture: &mut Aperture<'_>) {
        let pci = self.pci;
        if self.latch().latched() != 0 {
            if let Some((head, tail)) = self.latch().halt_msgq() {
                if head != tail && tail < pmu_fbq::ELEMENTS {
                    let slot = self.surface
                        + u64::from(pmu_fbq::MSGQ_OFFSET + tail * pmu_fbq::MESSAGE_ELEMENT);
                    for index in 0..16 {
                        let word = aperture.read(slot + 4 * index).unwrap_or(u32::MAX);
                        note(pci, note::HALT_MSGQ, word);
                    }
                }
            }
            return;
        }
        let bytes = core::mem::size_of::<[u32; gp100_halt::WORDS]>();
        let raw = unsafe { nv_rs_rom_buffer_alloc(bytes) };
        if raw.is_null() {
            return;
        }
        // SAFETY: zeroed allocation of the dump's size, freed below.
        let dump = unsafe { &mut *raw.cast::<[u32; gp100_halt::WORDS]>() };
        gp100_halt::capture(&mut *aperture.guard, dump);
        note_halt_dump(pci, 2, 0, dump);
        unsafe { nv_rs_rom_buffer_free(raw) };
    }

    /// One query on the low-priority queue with the watchdog in every wait pass. Returns the
    /// value to note (firmware status, or 0x1_0000 | status for a transport refusal); a
    /// timeout or refusal sets `stopped` (the transport takes nothing after it). Err only for
    /// a watchdog trip (PMU stopped, PWM restored).
    fn query(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &mut [u8],
        scratch: usize,
        summary: &mut Summary,
    ) -> Result<u32, i32> {
        let plain = Posting {
            queue: pmu_fbq::Queue::Low,
            short: false,
            expect: 0,
            moves: true,
            pmgr: false,
        };
        self.query_on(aperture, transport, request, scratch, summary, plain)
    }

    /// `query` on either queue, with the short-reply form for flag-2 requests
    /// (`Transport::execute_short_reply`); a status equal to `posting.expect` (an `NvStatus`
    /// value) is not counted as a refusal. A request that can move a clock or a rail
    /// (`posting.moves`) goes out only after the guard's pace is back at 1 ms (`pace_fast`);
    /// otherwise it is not sent and fails as a failed guard check does (phase 14, -5).
    fn query_on(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &mut [u8],
        scratch: usize,
        summary: &mut Summary,
        posting: Posting,
    ) -> Result<u32, i32> {
        if posting.moves {
            if let Err(error) = self.pace_fast() {
                return Err(self.fail(14, error));
            }
        }
        let result = self.query_send(aperture, transport, request, scratch, summary, posting);
        if posting.moves {
            self.pace_done();
        }
        result
    }

    /// The guard's pace back at 1 ms with a whole pass at 1 ms completed since
    /// (`Guard::fast_now`), before anything that can move a clock or a rail. Ok at once with
    /// `gp100_pmu_guard_idle_ms` off or no guard running.
    fn pace_fast(&mut self) -> Result<(), i32> {
        self.guard.as_ref().map_or(Ok(()), Guard::fast_now)
    }

    /// The request `pace_fast` allowed has finished; the pace stays at 1 ms until the next
    /// verified idle arrival (`pace_idle`).
    fn pace_done(&mut self) {
        if let Some(guard) = self.guard.as_ref() {
            guard.request_done();
        }
    }

    /// The plan held and the card arrived at its idle point (rung 0) through a verified idle
    /// move (clocks arrived, rails read back): the guard may slow down (`Guard::idle_point`).
    fn pace_idle(&mut self) {
        if !self.holding || self.plan.is_none() || self.rung != 0 {
            return;
        }
        if let Some(guard) = self.guard.as_ref() {
            guard.idle_point();
        }
    }

    #[inline(never)]
    fn query_send(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &mut [u8],
        scratch: usize,
        summary: &mut Summary,
        posting: Posting,
    ) -> Result<u32, i32> {
        let latch = self.latch();
        let mut io = FbqIo {
            aperture,
            surface: self.surface,
            pci: self.pci,
            window: &raw const self.window,
            tripped: None,
            latch,
            clock: LinuxClock,
        };
        summary.sent += 1;
        let before = read_queues(io.aperture.guard);
        let result = if posting.short {
            transport.execute_short_reply(&mut io, posting.queue, request, scratch)
        } else {
            transport.execute_with_scratch(&mut io, posting.queue, request, scratch)
        };
        let tripped = io.tripped;
        if posting.pmgr && transport.last_execute_published() {
            // Before the checks below: a trip or halt they find came after this request.
            self.pmgr = self.pmgr.posted();
        }
        if let Some((breach, now)) = tripped {
            return Err(self.trip(aperture.guard, 14, breach, &now));
        }
        if matches!(result, Ok(pmu_fbq::TIMEOUT) | Err(_)) {
            self.diagnose(aperture, transport, &before);
        }
        self.check(aperture.guard, 14)?;
        Ok(match result {
            Ok(status) => {
                if status.0 != posting.expect {
                    summary.refused += 1;
                }
                if status == pmu_fbq::TIMEOUT || transport.has_failed() {
                    summary.stopped = true;
                }
                status.0
            }
            Err(status) => {
                summary.stopped = true;
                0x1_0000 | status.0
            }
        })
    }

    /// One pass over the surface outside the queues, 0x10600..0x10644 and `skip`: `Boot` notes
    /// non-zero words, `Fill` writes the pattern, `Changed` notes words that are not the
    /// pattern and writes it back. The PWM is checked every 1024 words (a trip fails with the
    /// PMU stopped and the PWM restored).
    #[inline(never)]
    fn scan(
        &mut self,
        aperture: &mut Aperture<'_>,
        scan: Scan,
        found: &mut gp100_rtos::Ranges,
        skip: &gp100_rtos::Ranges,
    ) -> Result<(), i32> {
        let mut offset = 0u32;
        let mut words = 0u32;
        while offset < SURFACE_BYTES {
            if let Some(end) = gp100_rtos::skipped(offset, skip) {
                offset = end;
                continue;
            }
            let address = self.surface + u64::from(offset);
            match scan {
                Scan::Boot => {
                    if aperture.read(address)? != 0 {
                        found.add(offset);
                    }
                }
                Scan::Fill => {
                    aperture.write(address, gp100_rtos::PATTERN)?;
                    found.bytes += 4;
                }
                Scan::Changed => {
                    if aperture.read(address)? != gp100_rtos::PATTERN {
                        found.add(offset);
                        aperture.write(address, gp100_rtos::PATTERN)?;
                    }
                }
            }
            offset += 4;
            words += 1;
            if words % 1024 == 0 {
                self.check(aperture.guard, 14)?;
                if words % 8192 == 0 {
                    unsafe { nv_rs_os_schedule_tick() };
                }
            }
        }
        self.check(aperture.guard, 14)
    }

    /// Mode 4 (stage 3), after phase 11 and in place of the stage 2 queries: the requests of
    /// step `gp100_pmu_step` (`gp100_replay::PLAN`) on the transport the bootstrap left ready,
    /// in stock order, each reply checked; the first reply that is not status 0, a timeout or a
    /// transport refusal ends the step. Members are written into the surface first (zero-filled
    /// region, then the bytes); the CRC32 of every member and request body is noted so it can be
    /// compared with the decoder's output for the stock recording.
    ///
    /// Steps 1..3 refuse to start without the private image (and with an image that fails its
    /// checks). Refusals and stops are noted and do not fail the bring-up; a watchdog trip does
    /// (PMU stopped, both regulators restored). The transport is shut down at the end.
    #[inline(never)]
    pub(crate) fn replay_board(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        if self.mode != 4 {
            return Ok(());
        }
        let pci = self.pci;
        let steps = gp100_replay::steps(self.step);
        note(pci, note::REPLAY_STEP, self.step);
        note(
            pci,
            note::REPLAY_STEP,
            steps.map_or(u32::MAX, |steps| steps.count() as u32),
        );
        if self.snapshot.is_none() || self.transport.is_null() {
            return Ok(());
        }
        for line in 0..32 {
            let word = aperture.guard.read(0xd610 + 4 * line).unwrap_or(u32::MAX);
            note(pci, note::REPLAY_GPIO, word);
        }
        let transport = unsafe { &mut *self.transport };
        if !transport.is_ready() {
            note(pci, note::REPLAY_REFUSED, 1);
            note(pci, note::REPLAY_REFUSED, 0);
            return Ok(());
        }
        let result = match steps {
            Some(steps) if steps.count() > 0 => self.replay(aperture, transport, steps),
            _ => Ok(true),
        };
        // Step 15 holding a rung keeps the transport for the walk down (`release`).
        if !self.holding {
            transport.shut_down();
        }
        match result {
            Ok(true) => {
                self.check(aperture.guard, 15)?;
                self.reached(15);
                Ok(())
            }
            Ok(false) => self.check(aperture.guard, 15),
            Err(error) => Err(error),
        }
    }

    /// The requests of `steps`. Ok(true) when every one was sent and answered with status 0.
    #[inline(never)]
    fn replay(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        steps: gp100_replay::Steps,
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let refuse = |reason: u32, detail: u32| {
            note(pci, note::REPLAY_REFUSED, reason);
            note(pci, note::REPLAY_REFUSED, detail);
            Ok(false)
        };
        if self.replay.is_null() {
            return refuse(2, 0);
        }
        // SAFETY: the heap copy lives as long as the storage and is never written.
        let bytes = unsafe { core::slice::from_raw_parts(self.replay.add(8), self.replay_bytes) };
        let image = match gp100_replay::Image::parse(bytes) {
            Ok(image) => image,
            Err(error) => {
                note(pci, note::REPLAY_IMAGE, error.code());
                return refuse(3, error.code());
            }
        };
        note(pci, note::REPLAY_IMAGE, 0);
        // The request buffer on the heap (the kernel's fixed stack frame limit).
        let raw = unsafe { nv_rs_rom_buffer_alloc(gp100_replay::MAX_REQUEST) }.cast::<u8>();
        if raw.is_null() {
            return Err(self.fail(15, -12));
        }
        let result = self.replay_with(aperture, transport, steps, &image, unsafe {
            &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>()
        });
        unsafe { nv_rs_rom_buffer_free(raw.cast()) };
        result
    }

    #[inline(never)]
    fn replay_with(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        steps: gp100_replay::Steps,
        image: &gp100_replay::Image<'_>,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let refuse = |reason: u32, detail: u32| {
            note(pci, note::REPLAY_REFUSED, reason);
            note(pci, note::REPLAY_REFUSED, detail);
            Ok(false)
        };
        let mut summary = Summary::default();
        let mut mask = None;
        let mut last = 0u32;
        let mut readback = [0u32; point::RAILS];
        let mut evaluated = None;
        for request in gp100_replay::plan().iter() {
            // `gp100_pmgr`: the PMGR SETs at their stock place; their answers do not end the plan.
            if request.pmgr && self.pmgr.wants(request.stock) {
                self.pmgr_set(aperture, transport, request, image, buffer)?;
                continue;
            }
            if !steps.sends(request) {
                continue;
            }
            let stock = u32::from(request.stock);
            note(
                pci,
                note::REPLAY_REQUEST,
                stock << 16 | u32::from(request.unit) << 8 | u32::from(request.function),
            );
            let member = match gp100_replay::member_of(request, image) {
                Ok(member) => member,
                Err(error) => return refuse(4, stock << 8 | error.code()),
            };
            if let Some(member) = member {
                self.write_member(aperture, &member)?;
                note(pci, note::REPLAY_MEMBER_CRC, member.offset);
                note(pci, note::REPLAY_MEMBER_CRC, member.crc32());
            }
            let built = match gp100_replay::build_request(request, image, mask, buffer) {
                Ok(built) => built,
                Err(error) => return refuse(4, stock << 8 | error.code()),
            };
            note(pci, note::REPLAY_BODY_CRC, gp100_replay::body_crc32(built));
            if request.stock == 40 {
                mask = Some(word_at(built, gp100_replay::HEADER_BYTES));
            }
            let idle = steps.extra & gp100_replay::EXTRA_IDLE != 0
                && request.stock == gp100_replay::PERFMON_INIT;
            if idle {
                idle_counters(pci, aperture.guard, 1);
            }
            let posting = Posting {
                queue: if request.high {
                    pmu_fbq::Queue::High
                } else {
                    pmu_fbq::Queue::Low
                },
                short: request.flags & 3 == 2,
                expect: pmu_reply::firmware_status(request.expect).0,
                moves: true,
                pmgr: false,
            };
            let status = self.query_on(
                aperture,
                transport,
                built,
                usize::from(request.scratch),
                &mut summary,
                posting,
            )?;
            last = stock;
            note(pci, note::REPLAY_STATUS, status);
            if posting.short {
                // The 16-byte reply header the firmware sent instead of the whole request.
                for index in 0..4 {
                    note(pci, note::REPLAY_VALUE, word_at(&transport.short_reply, 4 * index));
                }
            }
            if status != posting.expect || summary.stopped {
                break;
            }
            if idle {
                idle_counters(pci, aperture.guard, 2);
            }
            match request.stock {
                21 | 22 => {
                    let microvolts = word_at(built, 0x10);
                    note(pci, note::REPLAY_VALUE, microvolts);
                    readback[usize::from(request.stock - 21)] = microvolts;
                }
                41 => {
                    let mut words = [0u32; ladder::EVALUATED_WORDS];
                    for (index, word) in words.iter_mut().enumerate() {
                        *word = word_at(built, 0x10 + 4 * index);
                        note(pci, note::REPLAY_VALUE, *word);
                    }
                    evaluated = Some(words);
                }
                _ => {}
            }
            if let (gp100_replay::Source::Get { .. }, Some(member)) = (request.source, member) {
                let words = request.stock == 42 && unsafe { nv_rs_gp100_pmu_curve() } == 1;
                self.read_back(aperture, &member, words)?;
            }
        }
        let completed = summary.sent as usize == steps.count() && summary.refused == 0 && !summary.stopped;
        note(pci, note::REPLAY_SUMMARY, summary.sent);
        note(pci, note::REPLAY_SUMMARY, last);
        note(pci, note::REPLAY_SUMMARY, u32::from(completed));
        // Every step that sends a voltage or clock request (a point) first checks that the
        // ladders, first points and limits at this address were made for this card.
        if completed && steps.point != 0 && self.ladder_refused(evaluated) {
            return Ok(false);
        }
        match SubStep::from_u8(steps.point) {
            Some(sub) if completed => {
                self.operating_point(aperture, transport, sub, readback, buffer)
            }
            None if completed && steps.point == gp100_replay::LADDER_POINT => {
                self.climb(aperture, transport, readback, buffer)
            }
            _ => Ok(completed),
        }
    }

    /// Whether the card is refused for the per-card values (`gp100_ladder::ladder_fits`: the
    /// board, a ladder at the address, the rail limits NVIDIA's firmware evaluated for it in
    /// #41). Refused: one note (`REPLAY_REFUSED` 5, the code), one kernel warning, and nothing
    /// is sent, so the card keeps its boot clocks and boot voltage. A card that fits gets no
    /// note.
    fn ladder_refused(&self, evaluated: Option<[u32; ladder::EVALUATED_WORDS]>) -> bool {
        let pci = self.pci;
        let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
        let known = unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) };
        let address = if known {
            (domain, bus, dev, func)
        } else {
            (u16::MAX, 0, 0, 0)
        };
        let (vendor, device) = pci_ids(pci);
        let result = if ladder_recorded() {
            ladder::ladder_fits(vendor, device, address, evaluated)
        } else {
            Err(ladder::NotThisCard::Disabled)
        };
        let Err(refusal) = result else {
            return false;
        };
        let (code, event, a, b, c) = match refusal {
            ladder::NotThisCard::Board { vendor, device } => {
                let ids = u32::from(vendor) << 16 | u32::from(device);
                (1, 6, ids, 0, 0)
            }
            ladder::NotThisCard::Address => (2, 8, 2, 0, 0),
            ladder::NotThisCard::Unevaluated => (3, 8, 3, 0, 0),
            ladder::NotThisCard::Same { index, uv } => (4, 8, 4 << 8 | u32::from(index), uv, 0),
            ladder::NotThisCard::Limit {
                rail,
                uv,
                low_uv,
                high_uv,
            } => (5, 7, u32::from(rail) << 24 | uv & 0xff_ffff, low_uv, high_uv),
            // The message's "code 0x600" with the difference found (µV).
            ladder::NotThisCard::Difference { uv, .. } => (6, 8, 6 << 8, uv, 0),
            ladder::NotThisCard::Disabled => (7, 8, 7, 0, 0),
        };
        note(pci, note::REPLAY_REFUSED, 5);
        note(pci, note::REPLAY_REFUSED, code);
        unsafe { nv_rs_gp100_limit_log(pci, event, a, b, c) };
        true
    }

    /// Step 3.4 sub-step `sub` after step 9's requests (`gp100_operating_point`), `readback` the
    /// #21/#22 rail voltages. Ok(true) when every action went as expected. A point that fails
    /// the hard limits is not sent and ends the sub-step; so does any status other than 0, a
    /// counter that never reports, or a rail read that is not the expected value (except after
    /// the raised point of c: the point back down is still sent, the sub-step is then not
    /// complete).
    #[inline(never)]
    fn operating_point(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        sub: SubStep,
        readback: [u32; point::RAILS],
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let actions = sub.actions();
        note(pci, note::POINT_STEP, sub as u32);
        note(pci, note::POINT_STEP, actions.len() as u32);
        let Some(snapshot) = self.snapshot else {
            return Ok(false);
        };
        let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
        // An unknown address keeps the zeros, which `first_point_uv` gives the higher pair.
        let _ = unsafe { nv_rs_pci_bdf(pci, &mut domain, &mut bus, &mut dev, &mut func) };
        let mut limits = Limits {
            minimum_uv: point::first_point_uv(domain, bus, dev, func),
            second_minimum_uv: point::second_point_uv(domain, bus, dev, func),
            readback_uv: readback,
            cap_uv: point::window_caps(
                self.window.vid_floor(),
                self.window.pwm_cap(),
                snapshot.0[2],
            ),
            reported_khz: [0; 4],
        };
        note(pci, note::POINT_STEP, limits.cap_uv[0]);
        note(pci, note::POINT_STEP, limits.cap_uv[1]);
        note(pci, note::POINT_STEP, limits.minimum_uv[0]);
        note(pci, note::POINT_STEP, limits.minimum_uv[1]);
        let mut summary = Summary::default();
        let mut expected = true;
        let mut done = 0u32;
        // Away from the first point at the read-backs (c's raised point, 3.5c's second point):
        // a later failure still sends the point back down.
        let mut away = false;
        let mut point_ns = LinuxClock.monotonic_ns();
        // The last point sent (None: the state step 9 left, the read-backs and the counters).
        let mut previous: Option<point::Point> = None;
        let mut moment = 0u32;
        let mut index = 0usize;
        while let Some(&action) = actions.get(index) {
            let ok = match action {
                Action::Sample => {
                    self.point_samples(aperture, transport, buffer, &mut limits, &mut summary)?
                }
                Action::Rails => {
                    let want = point::expected_rails(sub, index, readback);
                    self.point_rails(aperture, transport, buffer, want, &mut summary)?
                }
                Action::ControllersOff => {
                    let bytes = point::controllers_off(buffer).unwrap_or(0);
                    let request = &mut buffer[..bytes];
                    self.point_send(aperture, transport, request, 128, true, &mut summary)? == 0
                }
                Action::Point {
                    raise_uv,
                    direction: _,
                    clocks,
                } => {
                    let target = point::point_with(&limits, raise_uv, clocks);
                    let from = previous.unwrap_or(point::Point {
                        rails: readback.map(|uv| point::Rail {
                            target_uv: uv,
                            floor_uv: uv,
                        }),
                        clocks: limits.reported_khz,
                    });
                    // The order follows from the move itself (`point::order`); the action's
                    // direction only marks the point back down.
                    let checked = point::check_point(&target, &limits, clocks, sub.exact())
                        .and_then(|()| {
                            point::order(&from, &target).ok_or(point::Refused {
                                reason: point::Refusal::Mixed,
                                index: 0,
                            })
                        });
                    match checked {
                        Ok(order) => {
                            let (posted, sent) = self.point_triplet(
                                aperture,
                                transport,
                                buffer,
                                &target,
                                order,
                                &mut summary,
                            )?;
                            point_ns = LinuxClock.monotonic_ns();
                            if posted {
                                previous = Some(target);
                            }
                            if sent {
                                away = raise_uv > 0 || clocks != point::Clocks::First;
                            }
                            sent
                        }
                        Err(refused) => {
                            note(pci, note::POINT_REFUSED, refused.code());
                            note(pci, note::POINT_REFUSED, index as u32);
                            false
                        }
                    }
                }
                Action::Dwell => {
                    self.dwell(aperture, point::DWELL_MS)?;
                    true
                }
                Action::Resample => {
                    self.point_resample(aperture, transport, buffer, &mut summary)?
                }
                Action::Snapshot => {
                    moment += 1;
                    self.point_snapshot(aperture, moment)?;
                    true
                }
                Action::Watch => {
                    self.point_watch(aperture, transport, buffer, point_ns, &mut summary)?
                }
            };
            done += 1;
            note(pci, note::POINT_ACTION, (index as u32) << 8 | u32::from(ok));
            index += 1;
            if !ok {
                expected = false;
                // A point that failed ends the sub-step; anything else after a point that left
                // the first point jumps to the point back down, unless the transport stopped.
                let back = actions[index..]
                    .iter()
                    .position(|action| {
                        matches!(
                            action,
                            Action::Point {
                                direction: point::Direction::Down,
                                ..
                            }
                        )
                    })
                    .map(|offset| index + offset);
                match back {
                    Some(down)
                        if away
                            && !summary.stopped
                            && !matches!(action, Action::Point { .. }) =>
                    {
                        index = down;
                    }
                    _ => break,
                }
            }
        }
        note(pci, note::POINT_SUMMARY, summary.sent);
        note(pci, note::POINT_SUMMARY, done);
        let completed = expected && done as usize == actions.len();
        note(pci, note::POINT_SUMMARY, u32::from(completed));
        Ok(completed)
    }

    /// One step 3.4 request on the low-priority queue (no scratch): `REPLAY_REQUEST` with the
    /// stock index it stands for, its body CRC and its status when `loud`. Returns the status
    /// (0 good; a transport refusal or timeout also ends the sub-step through `stopped`).
    #[inline(never)]
    fn point_send(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        request: &mut [u8],
        stock: u32,
        loud: bool,
        summary: &mut Summary,
    ) -> Result<u32, i32> {
        let pci = self.pci;
        if request.len() <= gp100_replay::HEADER_BYTES {
            summary.stopped = true;
            return Ok(u32::MAX);
        }
        if loud {
            let call = stock << 16 | u32::from(request[1]) << 8 | u32::from(request[2]);
            note(pci, note::REPLAY_REQUEST, call);
            note(pci, note::REPLAY_BODY_CRC, gp100_replay::body_crc32(request));
        }
        let status = self.query(aperture, transport, request, 0, summary)?;
        if loud || status != 0 {
            note(pci, note::REPLAY_STATUS, status);
        }
        Ok(if summary.stopped && status == 0 {
            u32::MAX
        } else {
            status
        })
    }

    /// The counters of every domain: up to `SAMPLE_TRIES` samples `SAMPLE_GAP_MS` apart until
    /// one reports. True when all four reported.
    #[inline(never)]
    fn point_samples(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        limits: &mut Limits,
        summary: &mut Summary,
    ) -> Result<bool, i32> {
        let pci = self.pci;
        for (slot, &domain) in point::DOMAINS.iter().enumerate() {
            let mut khz = 0;
            let mut tries = 0;
            while tries < point::SAMPLE_TRIES && khz == 0 {
                if tries > 0 {
                    self.dwell(aperture, point::SAMPLE_GAP_MS)?;
                }
                let bytes = point::sample_request(domain, buffer).unwrap_or(0);
                let request = &mut buffer[..bytes];
                let loud = tries == 0;
                let status = self.point_send(aperture, transport, request, 154, loud, summary)?;
                tries += 1;
                if status != 0 {
                    break;
                }
                khz = point::sample_khz(&buffer[..bytes], domain);
            }
            note(pci, note::POINT_SAMPLE, domain);
            note(pci, note::POINT_SAMPLE, tries);
            note(pci, note::POINT_SAMPLE, khz);
            limits.reported_khz[slot] = khz;
            if khz == 0 {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// One sample of each `RESAMPLED` counter, noted only. True when both answered status 0.
    #[inline(never)]
    fn point_resample(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        summary: &mut Summary,
    ) -> Result<bool, i32> {
        let pci = self.pci;
        for domain in point::RESAMPLED {
            let bytes = point::sample_request(domain, buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            if self.point_send(aperture, transport, request, 154, true, summary)? != 0 {
                return Ok(false);
            }
            note(pci, note::POINT_RESAMPLE, domain);
            note(pci, note::POINT_RESAMPLE, point::sample_khz(&buffer[..bytes], domain));
        }
        Ok(true)
    }

    /// Step 3.5's clock-area snapshot (`POINT_SNAPSHOT`): one 32-bit read of each
    /// `CLOCK_SNAPSHOT` register, nothing written; then the guard.
    #[inline(never)]
    fn point_snapshot(&mut self, aperture: &mut Aperture<'_>, moment: u32) -> Result<(), i32> {
        let pci = self.pci;
        note(pci, note::POINT_SNAPSHOT, moment);
        let mut mismatch = 0;
        for (index, &(register, _)) in point::CLOCK_SNAPSHOT.iter().enumerate() {
            let value = aperture.guard.read(register).map_err(|e| self.fail(15, e))?;
            note(pci, note::POINT_SNAPSHOT, value);
            mismatch |= point::snapshot_bit(index, value);
        }
        note(pci, note::POINT_SNAPSHOT, mismatch);
        self.check(aperture.guard, 15)
    }

    /// Step 3.5's watch: `WATCH_MS`, each `RESAMPLED` counter every `WATCH_GAP_MS` with the
    /// guard checked on every pass (`dwell`); first samples and changes as `POINT_WATCH`, the
    /// last as `POINT_WATCH_END`. True when every sample answered status 0.
    #[inline(never)]
    fn point_watch(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        point_ns: u64,
        summary: &mut Summary,
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let started = LinuxClock.monotonic_ns();
        let mut last = [None::<u32>; point::RESAMPLED.len()];
        let mut samples = 0u32;
        let mut ok = true;
        'watch: loop {
            for (slot, &domain) in point::RESAMPLED.iter().enumerate() {
                let bytes = point::sample_request(domain, buffer).unwrap_or(0);
                let request = &mut buffer[..bytes];
                if self.point_send(aperture, transport, request, 154, false, summary)? != 0 {
                    ok = false;
                    break 'watch;
                }
                let khz = point::sample_khz(&buffer[..bytes], domain);
                if last[slot] != Some(khz) {
                    note(pci, note::POINT_WATCH, domain);
                    note(pci, note::POINT_WATCH, elapsed_ms(point_ns));
                    note(pci, note::POINT_WATCH, khz);
                    last[slot] = Some(khz);
                }
            }
            samples += 1;
            if elapsed_ms(started) >= point::WATCH_MS {
                break;
            }
            self.dwell(aperture, point::WATCH_GAP_MS)?;
        }
        let at = elapsed_ms(point_ns);
        for (&domain, khz) in point::RESAMPLED.iter().zip(last) {
            note(pci, note::POINT_WATCH_END, domain);
            note(pci, note::POINT_WATCH_END, at);
            note(pci, note::POINT_WATCH_END, khz.unwrap_or(0));
            note(pci, note::POINT_WATCH_END, samples);
        }
        Ok(ok)
    }

    /// Both rails as the firmware reports them and as the host reads the regulators. True when
    /// all four equal `want`.
    #[inline(never)]
    fn point_rails(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        want: [u32; point::RAILS],
        summary: &mut Summary,
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let mut firmware = [0u32; point::RAILS];
        for (rail, value) in firmware.iter_mut().enumerate() {
            let bytes = point::rail_request(rail as u8, buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            let stock = 21 + rail as u32;
            if self.point_send(aperture, transport, request, stock, true, summary)? != 0 {
                return Ok(false);
            }
            *value = point::rail_uv(&buffer[..bytes]);
        }
        let pwm = read_pwm(aperture.guard).map_err(|e| self.fail(15, e))?;
        let mut lines = [0u32; 7];
        for (line, register) in lines.iter_mut().zip(gp100_guard::VID_LINES) {
            *line = aperture.guard.read(register).map_err(|e| self.fail(15, e))?;
        }
        let host = [
            gp100_guard::vid_code(&lines).map_or(0, gp100_guard::vid_microvolts),
            gp100_guard::pwm_microvolts(pwm.duty1(), pwm.0[2]),
        ];
        for value in [firmware[0], firmware[1], host[0], host[1]] {
            note(pci, note::POINT_RAILS, value);
        }
        note(pci, note::POINT_RAILS, want[0]);
        note(pci, note::POINT_RAILS, want[1]);
        self.check(aperture.guard, 15)?;
        Ok(firmware == want && host == want)
    }

    /// One point that passed its hard limits, in the `order` `gp100_operating_point::order`
    /// gave for it (the only way a point is sent): sanity check, voltage, clocks when a target
    /// rises; sanity check, clocks, voltage when one falls. Returns (posted: the sanity check
    /// answered 0 so a setting request went out, all three answered status 0). The ladder's
    /// moves send the same requests in two parts around the arrival watch (`move_begin`,
    /// `move_end`).
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn point_triplet(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        target: &point::Point,
        order: point::Order,
        summary: &mut Summary,
    ) -> Result<(bool, bool), i32> {
        self.note_targets(target, order);
        let parts = 0..3;
        let failed =
            self.point_requests(aperture, transport, buffer, target, order, parts, summary)?;
        Ok(match failed {
            None => (true, true),
            Some(index) => (index > 0, false),
        })
    }

    /// `POINT_TARGET`: both rails' target and floor, then 1 when the clocks go first.
    fn note_targets(&self, target: &point::Point, order: point::Order) {
        for rail in &target.rails {
            note(self.pci, note::POINT_TARGET, rail.target_uv);
            note(self.pci, note::POINT_TARGET, rail.floor_uv);
        }
        let down = matches!(order, point::Order::ClockFirst);
        note(self.pci, note::POINT_TARGET, u32::from(down));
    }

    /// The requests `parts` of the point's triplet (`gp100_operating_point::triplet`), in
    /// order. Returns the index of the first that did not answer 0 (None: all did). With the
    /// voltage first the clock request waits for both regulators (`rails_before_clocks`); when
    /// they do not arrive it is not sent and its index returned.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn point_requests(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        target: &point::Point,
        order: point::Order,
        parts: core::ops::Range<usize>,
        summary: &mut Summary,
    ) -> Result<Option<usize>, i32> {
        for (index, (unit, function, stock)) in point::triplet(order).into_iter().enumerate() {
            if !parts.contains(&index) {
                continue;
            }
            let clocks_last = unit == point::CLK_UNIT && order == point::Order::VoltageFirst;
            if clocks_last && !self.rails_before_clocks(aperture, target)? {
                return Ok(Some(index));
            }
            let bytes = if unit == point::VOLT_UNIT {
                point::volt_request(target, function, buffer)
            } else {
                point::clock_request(target, order.domains(), buffer)
            };
            let request = &mut buffer[..bytes.unwrap_or(0)];
            let stock = u32::from(stock);
            if self.point_send(aperture, transport, request, stock, true, summary)? != 0 {
                return Ok(Some(index));
            }
        }
        Ok(None)
    }

    /// This card's ladder (`gp100_ladder::ladder`; None for any other address).
    fn card_ladder(&self) -> Option<&'static [Rung]> {
        let (mut domain, mut bus, mut dev, mut func) = (0u16, 0u8, 0u8, 0u8);
        let known = unsafe { nv_rs_pci_bdf(self.pci, &mut domain, &mut bus, &mut dev, &mut func) };
        let (vendor, device) = pci_ids(self.pci);
        if !known || !ladder::ladder_board(vendor, device) || !ladder_recorded() {
            return None;
        }
        ladder::ladder(domain, bus, dev, func)
    }

    /// Stage 3.6 (step 15) after step 9's requests, `readback` the #21/#22 rail voltages: step
    /// 10's actions (counters, rails, frequency controllers off, rails), the whole plan checked
    /// (`gp100_ladder::check_plan`), then one rung at a time from rung 0 to `gp100_pmu_point`,
    /// each move checked again (`check_move`), sent in its order, watched until the GPC clock
    /// arrives, and its rails read back. Any status other than 0, a counter that does not
    /// arrive or rails that are not the targets walk back down to rung 0 at once. At the top
    /// the card stays (`holding`) until `release` (teardown) or `hold_tick` (time limit, guard
    /// trip); with `gp100_pmu_hold_s` 0 it walks down at once. Ok(true) when the rung asked for
    /// was reached.
    ///
    /// Stage 3.7 (`gp100_pmu_perf`): the card's built-in plan instead (`gp100_ladder::plan`):
    /// rung 0, then its top rung in one move (`check_jump`; voltage first), held until teardown
    /// (or `gp100_pmu_hold_s` with `gp100_pmu_perf=2`), and back to rung 0 in one move (clocks
    /// first). A top that does not arrive goes back to rung 0 in one move at once, unless it is
    /// held low (`plan_climb`).
    #[inline(never)]
    fn climb(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        readback: [u32; point::RAILS],
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<bool, i32> {
        let pci = self.pci;
        let Some(snapshot) = self.snapshot else {
            return Ok(false);
        };
        // Stage 3.7: the plan replaces `gp100_pmu_point` and the rung-by-rung moves.
        let plan = self.plan;
        if plan.is_none() && self.perf != Some(Perf::Off) {
            let refused = ladder::Refused {
                reason: ladder::Reason::NoPlan,
                index: 0,
            };
            self.note_perf(refused.code(), [0; point::RAILS]);
            return Ok(false);
        }
        let top = plan.map_or(self.point_parameter as usize, |plan| plan.aim());
        let Some(rungs) = plan.map(|plan| plan.rungs).or_else(|| self.card_ladder()) else {
            let refused = ladder::Refused {
                reason: ladder::Reason::NoLadder,
                index: 0,
            };
            note(pci, note::RUNG_REFUSED, refused.code());
            note(pci, note::RUNG_REFUSED, top as u32);
            return Ok(false);
        };
        let cap_uv = point::window_caps(
            self.window.vid_floor(),
            self.window.pwm_cap(),
            snapshot.0[2],
        );
        self.ladder_cap_uv = cap_uv;
        note(pci, note::POINT_STEP, gp100_replay::LADDER_POINT.into());
        let mut summary = Summary::default();
        let mut limits = Limits {
            readback_uv: readback,
            ..Limits::default()
        };
        let mut ready = self.point_samples(aperture, transport, buffer, &mut limits, &mut summary)?
            && self.point_rails(aperture, transport, buffer, readback, &mut summary)?;
        if ready {
            let bytes = point::controllers_off(buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            ready = self.point_send(aperture, transport, request, 128, true, &mut summary)? == 0
                && self.point_rails(aperture, transport, buffer, readback, &mut summary)?;
        }
        let current = point::Point {
            rails: readback.map(|uv| point::Rail {
                target_uv: uv,
                floor_uv: uv,
            }),
            clocks: limits.reported_khz,
        };
        let checked = match plan {
            Some(plan) => plan.check(&current, cap_uv),
            None => ladder::check_plan_with(rungs, top, &current, cap_uv, self.margin_uv),
        };
        let perf_code = plan.is_some().then(|| checked.err().map_or(0, ladder::Refused::code));
        for value in [
            top as u32,
            rungs.len() as u32,
            cap_uv[0],
            cap_uv[1],
            self.hold_limit_s,
            checked.err().map_or(0, ladder::Refused::code),
            self.margin_uv,
        ] {
            note(pci, note::LADDER_PLAN, value);
        }
        if let Some(code) = perf_code {
            self.note_perf(code, cap_uv);
        }
        if !ready || checked.is_err() {
            note(pci, note::LADDER_SUMMARY, top as u32);
            note(pci, note::LADDER_SUMMARY, NO_RUNG);
            note(pci, note::LADDER_SUMMARY, NO_RUNG);
            note(pci, note::LADDER_SUMMARY, summary.sent);
            note(pci, note::LADDER_SUMMARY, 0);
            return Ok(false);
        }
        let (from, reached, at, completed) = match plan {
            Some(plan) => {
                let summary = &mut summary;
                self.plan_climb(aperture, transport, buffer, &plan, current, summary)?
            }
            None => {
                let summary = &mut summary;
                let (from, reached, at) =
                    self.ladder_climb(aperture, transport, buffer, rungs, top, current, summary)?;
                (from, reached, at, reached == Some(top))
            }
        };
        self.rung = from.map_or(NO_RUNG, |rung| rung as u32);
        // Only rung 0 needs it, and the climb is never sent back down to rung 0: at rung 0 with
        // none reached, its own move missed.
        self.rung_known = from == reached;
        note(pci, note::LADDER_SUMMARY, top as u32);
        note(pci, note::LADDER_SUMMARY, reached.map_or(NO_RUNG, |rung| rung as u32));
        note(pci, note::LADDER_SUMMARY, self.rung);
        note(pci, note::LADDER_SUMMARY, summary.sent);
        note(pci, note::LADDER_SUMMARY, u32::from(completed));
        if completed && self.hold_limit_s > 0 {
            self.holding = true;
            self.hold_ns = LinuxClock.monotonic_ns();
            self.plan_rung = self.rung;
            note(pci, note::HOLD, self.rung);
            note(pci, note::HOLD, self.hold_limit_s);
            // Only a stage held low is held without having been reached (`plan_climb`): no
            // controllers there, they would add voltage.
            self.ctrl_start(aperture, transport, buffer, reached != from)?;
            // `gp100_pmgr`: the first board power reading now, not at the park loop's first
            // once-a-second wake, which comes after the first client was let in.
            self.pmgr_first_read(aperture, transport, buffer);
            self.i2c_first_read(aperture, transport);
            return Ok(true);
        }
        if let Some(rung) = from {
            let reason = if completed {
                HoldEnd::NoHold
            } else {
                HoldEnd::Failure
            };
            let started = LinuxClock.monotonic_ns();
            let walked = self.descend(aperture, transport, buffer, rungs, rung, at);
            // Stock unloads PMGR after its last point (`gp100_pmgr`); a trip in it is seen
            // by the next check.
            if walked.is_ok() {
                let _ = self.pmgr_unload(aperture, transport, buffer);
            }
            self.hub_restore(aperture.guard, hub_at::CLIMB);
            let (after, down) = walked?;
            self.end_hold(reason, rung, started, after, down);
        }
        Ok(completed)
    }

    /// The ladder's climb: rung 0, 1, ... `top`, one rung at a time, stopping at the first move
    /// that does not arrive. Returns (the rung the card is at, the highest rung reached, the
    /// point the card is at).
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn ladder_climb(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        rungs: &'static [Rung],
        top: usize,
        current: point::Point,
        summary: &mut Summary,
    ) -> Result<(Option<usize>, Option<usize>, point::Point), i32> {
        let mut at = current;
        let mut from: Option<usize> = None;
        let mut reached: Option<usize> = None;
        for to in 0..=top {
            let check = MoveCheck::Ladder;
            let moved =
                self.rung_move(aperture, transport, buffer, rungs, from, to, &at, check, summary)?;
            match moved {
                Moved::Arrived(point) => {
                    at = point;
                    from = Some(to);
                    reached = Some(to);
                }
                Moved::Sent(point, _) | Moved::HeldLow(point) => {
                    // Not arrived or not at its targets: back down from this rung.
                    at = point;
                    from = Some(to);
                    break;
                }
                Moved::NotSent => break,
            }
        }
        Ok((from, reached, at))
    }

    /// The plan's climb (`gp100_pmu_perf`): rung 0, stage 1 in one move, and with a stage 2 one
    /// more move up to it. A stage 2 that does not arrive or does not read back its rails goes
    /// back to stage 1 in one move (clocks first, `AfterStage2`), which is held if it arrives;
    /// a stage 2 refused unsent leaves the card at stage 1, which is held. A stage 1 held low
    /// (`gp100_held_low::Stage`, a warm card) is held as it is and stage 2 is not tried.
    /// `PLAN_STAGE` says which. Returns (the rung the card is at, the highest rung reached,
    /// the point the card is at, true when a stage is to be held).
    #[inline(never)]
    fn plan_climb(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        plan: &Plan,
        current: point::Point,
        summary: &mut Summary,
    ) -> Result<(Option<usize>, Option<usize>, point::Point, bool), i32> {
        let rungs = plan.rungs;
        let (mut at, mut from, mut reached) = (current, None, None);
        let first = if plan.top == 0 { &[0][..] } else { &[0, plan.top][..] };
        for &to in first {
            let check = MoveCheck::Plan;
            let moved =
                self.rung_move(aperture, transport, buffer, rungs, from, to, &at, check, summary)?;
            match moved {
                Moved::Arrived(point) => {
                    (at, from, reached) = (point, Some(to), Some(to));
                    if to == 0 {
                        // Stock raises the host clock divider once its first load point is set,
                        // then loads PMGR (`gp100_pmgr`; the card check has passed).
                        self.hub_raise(aperture.guard);
                        self.pmgr_load(aperture, transport, buffer)?;
                    }
                }
                Moved::HeldLow(point) => {
                    // Only the move to stage 1 ends so (`missed_move`, `STAGE_HELD_LOW`): the
                    // card keeps stage 1's voltage and the clock it gives there. Stage 2 is not
                    // tried, and `reached` stays rung 0: the stage's own clock did not arrive.
                    self.note_stage(1, Some(to), Left::HeldLow, false);
                    return Ok((Some(to), reached, point, true));
                }
                Moved::Sent(point, _) => {
                    self.note_stage(0, Some(to), Left::NotLeft, false);
                    return Ok((Some(to), reached, point, false));
                }
                Moved::NotSent => {
                    self.note_stage(0, from, Left::NotLeft, false);
                    return Ok((from, reached, at, false));
                }
            }
        }
        let Some(high) = plan.high.filter(|_| plan.top > 0) else {
            self.note_stage(1, from, Left::NotLeft, false);
            return Ok((from, reached, at, true));
        };
        let top = plan.top;
        let to_two = Some(top);
        let check = MoveCheck::Plan;
        let moved =
            self.rung_move(aperture, transport, buffer, rungs, to_two, high, &at, check, summary)?;
        let (two, outcome) = moved.outcome(at);
        let left = match AfterStage2::of(outcome) {
            AfterStage2::Hold => {
                self.note_stage(2, Some(high), Left::NotLeft, false);
                return Ok((Some(high), Some(high), two, true));
            }
            AfterStage2::StayAtStage1 => {
                self.note_stage(1, Some(top), Left::NotSent, false);
                return Ok((Some(top), reached, at, true));
            }
            AfterStage2::BackToStage1(left) => left,
        };
        let from_two = Some(high);
        let back = self.rung_move(
            aperture, transport, buffer, rungs, from_two, top, &two, check, summary,
        )?;
        let (one, outcome) = back.outcome(two);
        if ladder::hold_after_fallback(outcome) {
            self.note_stage(1, Some(top), left, true);
            return Ok((Some(top), reached, one, true));
        }
        // The failure path goes down to rung 0 from where the card is: stage 1 once the move
        // back was sent, stage 2 when nothing of it was set.
        let rung = if outcome == Outcome::NotSent { high } else { top };
        self.note_stage(0, Some(rung), left, false);
        Ok((Some(rung), reached, one, false))
    }

    /// `PLAN_STAGE` (see there).
    fn note_stage(&self, stage: u32, rung: Option<usize>, left: Left, back: bool) {
        for value in [
            stage,
            rung.map_or(NO_RUNG, |rung| rung as u32),
            left as u32,
            u32::from(back),
        ] {
            note(self.pci, note::PLAN_STAGE, value);
        }
    }

    /// One move of the ladder, from rung `from` (None: the state step 9 left) to rung `to`,
    /// `at` the point the card is at, in one piece (the climb, the ways down, the plan's
    /// stages): `move_begin`, its arrival watch with `ARRIVAL_GAP_MS` of dwell between the
    /// samples (the guard checked on every pass), `move_end`.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn rung_move(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        rungs: &'static [Rung],
        from: Option<usize>,
        to: usize,
        at: &point::Point,
        check: MoveCheck,
        summary: &mut Summary,
    ) -> Result<Moved, i32> {
        let begun =
            self.move_begin(aperture, transport, buffer, rungs, from, to, at, check, summary)?;
        if let Begun::Done(moved) = begun {
            return Ok(moved);
        }
        let arrived = loop {
            self.dwell(aperture, ladder::ARRIVAL_GAP_MS)?;
            match self.move_sample(aperture, transport, buffer, summary)? {
                Step::Wait => {}
                step => break step == Step::Arrived,
            }
        };
        self.move_end(aperture, transport, buffer, arrived, summary)
    }

    /// The first part of a move: `check_move` (`check_jump` for the plan's one move,
    /// `check_limit_jump` for a move of the application clock limit; `check`), the requests
    /// of its order up to and with the clock request, and the arrival watch's first sample.
    /// `Begun::Watch` when the clock has not arrived yet: the caller takes the next samples
    /// (`move_sample`, every `ARRIVAL_GAP_MS`) and ends the move (`move_end`).
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn move_begin(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        rungs: &'static [Rung],
        from: Option<usize>,
        to: usize,
        at: &point::Point,
        check: MoveCheck,
        summary: &mut Summary,
    ) -> Result<Begun, i32> {
        let pci = self.pci;
        let (cap_uv, margin_uv) = (self.ladder_cap_uv, self.margin_uv);
        let refused = |reason| ladder::Refused { reason, index: 0 };
        let checked = match (check, self.plan) {
            (MoveCheck::Plan, Some(plan)) => plan.check_jump(from, to, at, cap_uv),
            (MoveCheck::Limit { ceiling }, Some(plan)) => match from {
                Some(from) => plan.check_limit_jump(from, to, ceiling, at, cap_uv),
                None => Err(refused(ladder::Reason::NotAdjacent)),
            },
            (MoveCheck::Plan | MoveCheck::Limit { .. }, None) => {
                Err(refused(ladder::Reason::NoPlan))
            }
            (MoveCheck::Ladder, _) => {
                ladder::check_move_with(rungs, from, to, at, cap_uv, margin_uv)
            }
        };
        let (target, order) = match checked {
            Ok(checked) => checked,
            Err(refused) => {
                note(pci, note::RUNG_REFUSED, refused.code());
                note(pci, note::RUNG_REFUSED, to as u32);
                return Ok(Begun::Done(Moved::NotSent));
            }
        };
        let down = from.is_some_and(|from| to < from);
        note(pci, note::RUNG, (to as u32) << 8 | u32::from(down));
        note(pci, note::RUNG, target.rails[0].target_uv);
        note(pci, note::RUNG, target.rails[1].target_uv);
        note(pci, note::RUNG, target.clocks[0]);
        note(pci, note::RUNG, u32::from(matches!(order, point::Order::ClockFirst)));
        self.note_targets(&target, order);
        let clock = clock_part(order);
        let parts = 0..clock + 1;
        let failed =
            self.point_requests(aperture, transport, buffer, &target, order, parts, summary)?;
        match failed {
            None => {}
            Some(0) => return Ok(Begun::Done(Moved::NotSent)),
            // A setting request went out, a later one did not answer 0.
            Some(_) => return Ok(Begun::Done(Moved::Sent(target, Outcome::NotArrived))),
        }
        self.pending.target = target;
        self.pending.order = order;
        self.pending.rung = to;
        self.pending.watch = move_watch::Watch::new(target.clocks[0], now_ms());
        let limit = matches!(check, MoveCheck::Limit { .. });
        let up = from.is_some_and(|from| to > from);
        self.pending.low = held_low::Low::begin(limit, up, at, &target);
        self.stage_begin(up && matches!(check, MoveCheck::Plan), to);
        Ok(match self.move_sample(aperture, transport, buffer, summary)? {
            Step::Wait => Begun::Watch,
            step => {
                let arrived = step == Step::Arrived;
                Begun::Done(self.move_end(aperture, transport, buffer, arrived, summary)?)
            }
        })
    }

    /// One sample of the 0x1000 counter for a move's arrival watch (`gp100_move_watch::
    /// Watch`): a request whose status is not 0 ends the watch, not arrived.
    #[inline(never)]
    fn move_sample(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        summary: &mut Summary,
    ) -> Result<Step, i32> {
        let domain = point::DOMAINS[0];
        let bytes = point::sample_request(domain, buffer).unwrap_or(0);
        let request = &mut buffer[..bytes];
        if self.point_send(aperture, transport, request, 154, false, summary)? != 0 {
            self.pending.low.span.refused = true;
            return Ok(Step::NotArrived);
        }
        let khz = point::sample_khz(&buffer[..bytes], domain);
        self.pending.low.span.feed(khz);
        self.pending.stage.feed(khz);
        Ok(self.pending.watch.feed(now_ms(), khz))
    }

    /// The held-low candidate of the move that begins (`gp100_held_low::Stage`): the plan's
    /// move up to stage 1 when the rung below is its twin (`plan_up`: a move up checked as
    /// `MoveCheck::Plan`), none for every other move.
    #[inline(never)]
    fn stage_begin(&mut self, plan_up: bool, to: usize) {
        self.pending.stage = match &self.plan {
            Some(plan) if plan_up => held_low::Stage::begin(plan, to),
            _ => held_low::Stage::NONE,
        };
    }

    /// The end of a move after its watch: `RUNG_ARRIVAL`; not arrived, nothing more is sent
    /// (with the clocks first its voltage request stays unsent); arrived, the rest of its
    /// requests (the voltage when the clocks went first) and the rails read back.
    #[inline(never)]
    fn move_end(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        arrived: bool,
        summary: &mut Summary,
    ) -> Result<Moved, i32> {
        let pci = self.pci;
        note(pci, note::RUNG_ARRIVAL, self.pending.rung as u32);
        for value in self.pending.watch.notes() {
            note(pci, note::RUNG_ARRIVAL, value);
        }
        if !arrived {
            for value in self.pending.watch.watch_notes() {
                note(pci, note::RUNG_WATCH, value);
            }
        } else if self.pending.watch.gapped() {
            for value in self.pending.watch.gap_notes() {
                note(pci, note::RUNG_GAPS, value);
            }
        }
        let (target, order) = (self.pending.target, self.pending.order);
        if !arrived {
            return self.missed_move(aperture, transport, buffer, summary);
        }
        let parts = clock_part(order) + 1..3;
        let sent = self
            .point_requests(aperture, transport, buffer, &target, order, parts, summary)?
            .is_none();
        let want = [target.rails[0].target_uv, target.rails[1].target_uv];
        let rails = sent && self.point_rails(aperture, transport, buffer, want, summary)?;
        if !rails {
            return Ok(Moved::Sent(target, Outcome::Rails));
        }
        // The clock counted and both regulators at the targets: the way back is theirs now.
        let now = read_rails(aperture.guard, &self.window).map_err(|e| self.fail(15, e))?;
        let now = &now[..self.window.watched().len()];
        if let Some(next) = WayBack::arrived(&self.window, now, &target) {
            self.keep(aperture.guard, next)?;
        }
        Ok(Moved::Arrived(target))
    }

    /// A move whose clock did not arrive (`move_end`): `MOVE_MISSED` with the GPU temperature,
    /// then both rails read back (`point_rails`, read only) against what they should be (the
    /// targets when the voltage went first, the origin rung's when the clocks went first and
    /// the voltage request stayed unsent), unless a sample request was refused or the
    /// transport failed. A limit move up between two rungs with the same rails whose samples
    /// pass `gp100_held_low::held_low` and whose four rail readings are the targets ends held
    /// low (`RUNG_HELD_LOW`); so does the plan's move up to stage 1 whose samples pass
    /// `gp100_held_low::stage_held_low` with the four rail readings at the stage's targets
    /// (`STAGE_HELD_LOW`); everything else stays not arrived, as before.
    #[inline(never)]
    fn missed_move(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        summary: &mut Summary,
    ) -> Result<Moved, i32> {
        let target = self.pending.target;
        let read =
            !self.pending.low.span.refused && transport.is_ready() && !transport.has_failed();
        let temperature = gpu_temperature(aperture.guard);
        for value in [self.pending.rung as u32, temperature, u32::from(read)] {
            note(self.pci, note::MOVE_MISSED, value);
        }
        if !read {
            return Ok(Moved::Sent(target, Outcome::NotArrived));
        }
        let voltage_sent = matches!(self.pending.order, point::Order::VoltageFirst);
        let want = if voltage_sent {
            [target.rails[0].target_uv, target.rails[1].target_uv]
        } else {
            self.pending.low.origin_rails
        };
        let rails = self.point_rails(aperture, transport, buffer, want, summary)?;
        let at_targets = rails && voltage_sent;
        let (stage, span) = (&self.pending.stage, &self.pending.low.span);
        if stage.holds(target.clocks[0], span, at_targets) {
            self.note_stage_low(temperature);
            return Ok(Moved::HeldLow(target));
        }
        if !(at_targets && self.pending.low.holds(target.clocks[0])) {
            return Ok(Moved::Sent(target, Outcome::NotArrived));
        }
        let low = &self.pending.low;
        let values = [
            self.pending.rung as u32,
            low.origin_clock,
            target.clocks[0],
            low.span.min,
            low.span.max,
            low.span.samples,
        ];
        for value in values {
            note(self.pci, note::RUNG_HELD_LOW, value);
        }
        Ok(Moved::HeldLow(target))
    }

    /// `STAGE_HELD_LOW` (see there) and its kernel warning (`nv_rs_gp100_limit_log` 11: the
    /// stage's clock and the twin's in MHz as nvidia-smi shows them, the temperature), for the
    /// move in `pending`.
    #[inline(never)]
    fn note_stage_low(&self, temperature: u32) {
        let pci = self.pci;
        let (clock, stage) = (self.pending.target.clocks[0], &self.pending.stage);
        let values = [
            1,
            self.pending.rung as u32,
            clock,
            stage.run.min,
            stage.run.max,
            temperature,
            stage.run.samples,
        ];
        for value in values {
            note(pci, note::STAGE_HELD_LOW, value);
        }
        let mhz = |khz: u32| gp100_app_clock::shown_khz(khz) / 1000;
        // SAFETY: `pci` is the device this `Rtos` was made for; the function only logs.
        unsafe { nv_rs_gp100_limit_log(pci, 11, mhz(clock), mhz(stage.twin_clock), temperature) };
    }

    /// Rung by rung from `rung` (the card at `at`) down to rung 0, clocks first. A move that
    /// was sent but did not arrive or read back its targets does not stop the walk; one that
    /// was refused or not sent, or a stopped transport, does. Returns (the rung the card is
    /// at, true when that is rung 0 and every move went as expected; from a rung 0 that was
    /// never seen to arrive, `rung_known`, nothing is sent and it is false).
    #[inline(never)]
    fn walk_down(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        rungs: &'static [Rung],
        rung: usize,
        at: point::Point,
    ) -> Result<(usize, bool), i32> {
        let mut summary = Summary::default();
        let (mut rung, mut at) = (rung, at);
        let mut clean = move_watch::way_down_clean(rung, self.rung_known);
        while rung > 0 && !summary.stopped {
            let to = rung - 1;
            let moved = self.rung_move(
                aperture,
                transport,
                buffer,
                rungs,
                Some(rung),
                to,
                &at,
                MoveCheck::Ladder,
                &mut summary,
            )?;
            match moved {
                Moved::Arrived(point) => (rung, at) = (to, point),
                Moved::Sent(point, _) | Moved::HeldLow(point) => {
                    (rung, at, clean) = (to, point, false)
                }
                Moved::NotSent => {
                    clean = false;
                    break;
                }
            }
        }
        self.rung = rung as u32;
        Ok((rung, clean && rung == 0))
    }

    /// Back to rung 0 from `rung` (the card at `at`): with the plan in one move, clocks first
    /// (`check_jump` from the plan's own rungs, `check_limit_jump` from a rung an application
    /// clock limit moved to), otherwise rung by rung (`walk_down`). Returns as `walk_down`.
    #[inline(never)]
    fn descend(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        rungs: &'static [Rung],
        rung: usize,
        at: point::Point,
    ) -> Result<(usize, bool), i32> {
        let Some(plan) = self.plan.filter(|_| rung != 0) else {
            return self.walk_down(aperture, transport, buffer, rungs, rung, at);
        };
        let check = if plan.is_stop(rung) {
            MoveCheck::Plan
        } else {
            MoveCheck::Limit { ceiling: rung }
        };
        let mut summary = Summary::default();
        let moved = self.rung_move(
            aperture,
            transport,
            buffer,
            rungs,
            Some(rung),
            0,
            &at,
            check,
            &mut summary,
        )?;
        let (after, clean) = match moved {
            Moved::Arrived(_) => (0, true),
            Moved::Sent(..) | Moved::HeldLow(_) => (0, false),
            Moved::NotSent => (rung, false),
        };
        self.rung = after as u32;
        Ok((after, clean))
    }

    /// `PERF_PLAN` (see there).
    fn note_perf(&self, code: u32, cap_uv: [u32; point::RAILS]) {
        let perf = match self.perf {
            Some(Perf::Off) => 0,
            Some(Perf::UntilTeardown) => 1,
            Some(Perf::TimeLimit) => 2,
            None => u32::MAX,
        };
        let plan = self.plan;
        let khz = |rung: Option<usize>| {
            plan.zip(rung)
                .and_then(|(plan, rung)| plan.rungs.get(rung))
                .map_or(0, |rung| rung.clocks[0])
        };
        let (top, high) = (plan.map(|plan| plan.top), plan.and_then(|plan| plan.high));
        for value in [
            perf,
            code,
            top.map_or(NO_RUNG, |rung| rung as u32),
            khz(top),
            high.map_or(NO_RUNG, |rung| rung as u32),
            khz(high),
            self.plan_top_parameter,
            plan.map_or(0, |plan| plan.margin_uv),
            cap_uv[0],
            cap_uv[1],
            self.outer_uv,
            self.hold_limit_s,
        ] {
            note(self.pci, note::PERF_PLAN, value);
        }
    }

    /// `HOLD_END`; a walk down that did not reach rung 0 cleanly (`down` false) marks the
    /// regulators to be left as they are (`stuck`, see `finish`).
    fn end_hold(&mut self, reason: HoldEnd, held: usize, since_ns: u64, after: usize, down: bool) {
        let pci = self.pci;
        note(pci, note::HOLD_END, reason as u32);
        note(pci, note::HOLD_END, held as u32);
        note(pci, note::HOLD_END, elapsed_ms(since_ns));
        note(pci, note::HOLD_END, after as u32);
        note(pci, note::HOLD_END, u32::from(down));
        self.stuck = !down;
    }

    /// Step 15 holds a rung (runtime ticks and teardown call `hold_tick` and `release`).
    pub(crate) fn holding(&self) -> bool {
        self.holding
    }

    /// The application clock limit in force for the next `hold_tick` (kHz of the doubled GPC
    /// clock; None: none). Only stored here; the tick moves.
    pub(crate) fn set_clock_limit(&mut self, khz: Option<u32>) {
        self.clock_limit = khz;
    }

    /// The GPU's compute client start count for the next look (`gp100_idle_wake_alloc`).
    pub(crate) fn set_client_starts(&mut self, count: u32) {
        self.client_starts = count;
    }

    /// The clocks of the rung held (kHz of the doubled clocks, `DOMAINS` order: GPC2, XBAR2,
    /// LTC2, SYS2; None: not holding).
    pub(crate) fn held_clocks(&self) -> Option<[u32; 4]> {
        if !self.holding {
            return None;
        }
        self.held_point().map(|point| point.clocks)
    }

    /// Runtime tick while holding (process context, the node lock held, about once a second,
    /// and from every poll while a limit move is watched): a latched guard ends the hold (the
    /// guard already stopped the PMU and put both regulators back to the kept setting, so
    /// nothing is sent); a limit move in its watch takes its next sample and nothing else is
    /// done until it ends (`gp100_move_watch::tick_work`); `gp100_pmu_hold_s` passed walks
    /// down; otherwise the application clock limit is followed (`follow_limit`) before the
    /// sample.
    #[inline(never)]
    pub(crate) fn hold_tick(&mut self, aperture: &mut Aperture<'_>) {
        if !self.holding {
            return;
        }
        let failed = self.check(aperture.guard, 16).is_err();
        if failed {
            // As a failed check inside the watch: the move ends as an error.
            self.watch_failed(aperture);
        }
        if self.tripped() {
            self.end_tripped_watch(aperture);
            return;
        }
        if !failed && move_watch::tick_work(self.watching()).sample {
            if self.watch_step(aperture) {
                self.release(aperture, HoldEnd::Failure);
                return;
            }
            if self.tripped() {
                self.end_tripped_watch(aperture);
                return;
            }
            if !move_watch::tick_work(self.watching()).hold || !self.holding {
                return;
            }
            // The watch ended in this tick: the hold's work follows at once, so a limit, idle
            // or wake change that came during the watch is taken up now.
        }
        if failed {
            // A register read failed without a trip: try to walk down now.
            self.release(aperture, HoldEnd::Failure);
        } else if elapsed_ms(self.hold_ns) / 1000 >= self.hold_limit_s {
            self.release(aperture, HoldEnd::TimeLimit);
        } else {
            if self.ctrl_on && self.ctrl_low(aperture.guard) {
                self.end_tripped_watch(aperture);
                return;
            }
            self.idle_look(aperture.guard);
            self.follow_limit(aperture);
            if !self.holding {
                // The move failed and the plan walked down (`release`).
                return;
            }
            if self.tripped() {
                self.end_tripped_watch(aperture);
                return;
            }
            if self.watching() {
                // A limit move began its watch: its samples come first.
                return;
            }
            self.hold_sample(aperture);
            if self.tripped() {
                self.end_tripped_watch(aperture);
            }
        }
    }

    /// `end_tripped`, a limit move in its watch ended first (`watch_failed`, `LIMIT_DONE` or
    /// `LIMIT_BACK` 4).
    fn end_tripped_watch(&mut self, aperture: &mut Aperture<'_>) {
        self.watch_failed(aperture);
        self.end_tripped(aperture.guard);
    }

    /// Controllers on: both regulators as the host reads them, each against the held target
    /// (`gp100_ladder::below_held`). A regulator below its target on two reads in a row is
    /// outside the mode's window: `CTRL_LOW`, then the trip (PMU stopped, held targets back).
    /// The two reads may find different regulators low; both reports name the one of the second
    /// read (`gp100_ladder::still_below`). True when it tripped.
    #[inline(never)]
    fn ctrl_low(&mut self, guard: &mut LockedGpuRegisters) -> bool {
        let Some(held) = self.held_point() else {
            return false;
        };
        let want = held.rails.map(|rail| rail.target_uv);
        // Two reads: a GPIO-VID code read between two line writes is not a level.
        let first = host_rails(guard).ok().and_then(|uv| ladder::below_held(uv, want));
        let Some(first) = first else {
            return false;
        };
        let Ok(now) = host_rails(guard) else {
            return false;
        };
        let Some(rail) = ladder::still_below(first, now, want) else {
            return false;
        };
        for value in [rail as u32, now[rail], want[rail], elapsed_ms(self.hold_ns)] {
            note(self.pci, note::CTRL_LOW, value);
        }
        let Ok(readings) = read_rails(guard, &self.window) else {
            return false;
        };
        let breach = gp100_guard::Breach {
            index: if rail == 0 { gp100_guard::VID_FIRST } else { gp100_guard::PWM_DUTY_INDEX },
            code: gp100_guard::code::BELOW_HELD,
        };
        let _ = self.trip(guard, 17, breach, &readings);
        self.ctrl_on = false;
        true
    }

    /// The park loop's period while holding (ms): `gp100_idle::POLL_MS` with idle clocks on or
    /// a limit move in its watch (`ARRIVAL_GAP_MS` apart), 0 (once a second) otherwise.
    pub(crate) fn idle_poll_ms(&self) -> u32 {
        if self.holding && (self.idle_after_ms > 0 || self.watching()) {
            gp100_idle::POLL_MS
        } else {
            0
        }
    }

    /// A short wake of the park loop (between ticks, node lock held): one look for work
    /// (`idle_look`, reads only). True when the hold needs a tick now: the idle state changed
    /// (the target moved), the guard latched, or a limit move is watched (its next sample).
    #[inline(never)]
    pub(crate) fn hold_poll(&mut self, guard: &mut LockedGpuRegisters) -> bool {
        if !self.holding {
            return false;
        }
        if self.watching() {
            // Idle and wake are still seen during the watch; the move they ask for waits.
            self.idle_look(guard);
            return true;
        }
        if self.idle_after_ms == 0 {
            return false;
        }
        if self.tripped() {
            return true;
        }
        self.idle_look(guard)
    }

    /// One look for work (`gp100_idle::look`: GR status, then `ENGINE_STATUS` of every engine
    /// in the device info; reads only; with `gp100_idle_wake_alloc` a compute client start since
    /// the last look counts as work too), with idle clocks on and the plan held. Notes `IDLE`
    /// and `WOKE` when the state changes; true then.
    #[inline(never)]
    fn idle_look(&mut self, guard: &mut LockedGpuRegisters) -> bool {
        if !self.holding || self.idle_after_ms == 0 || self.plan.is_none() {
            return false;
        }
        if self.idle_engines == NO_ENGINES {
            let mut failed = None;
            let words = (0..gp100_idle::DEVICE_INFO_WORDS).map_while(|index| {
                match guard.read(gp100_idle::DEVICE_INFO + 4 * index) {
                    Ok(word) => Some(word),
                    Err(error) => {
                        failed = Some(error);
                        None
                    }
                }
            });
            let mask = gp100_idle::engine_mask(words);
            if let Some(error) = failed {
                self.idle_off(2, error as u32);
                return false;
            }
            if mask == 0 {
                self.idle_off(1, 0);
                return false;
            }
            self.idle_engines = u32::from(mask);
        }
        let mask = self.idle_engines as u16;
        // nouveau reads 0x400700 first, so that ENGINE_STATUS is up to date.
        let _ = guard.read(gp100_idle::GR_ACTIVITY);
        let gr = guard.read(gp100_idle::GR_STATUS).ok();
        let seen = gp100_idle::look(gr, mask, |id| {
            let offset = gp100_idle::ENGINE_STATUS + gp100_idle::ENGINE_STATUS_STRIDE * id;
            guard.read(offset).ok()
        });
        let started = self.wake_on_start && self.start_watch.sample(self.client_starts);
        if started {
            self.start_looks = self.start_looks.wrapping_add(1);
        }
        let now_ms = LinuxClock.monotonic_ns() / 1_000_000;
        match self.idle_watch.sample(now_ms, seen.idle() && !started, self.idle_after_ms) {
            Change::None => false,
            Change::WentIdle(quiet_ms) => {
                let quiet = quiet_ms.min(u64::from(u32::MAX)) as u32;
                for value in [quiet, self.rung, u32::from(mask), gr.unwrap_or(u32::MAX)] {
                    note(self.pci, note::IDLE, value);
                }
                true
            }
            Change::Woke(idle_ms) => {
                let (who, word) = if seen.idle() {
                    (gp100_idle::WOKE_BY_START, self.start_looks)
                } else {
                    seen.code()
                };
                let idle = idle_ms.min(u64::from(u32::MAX)) as u32;
                for value in [idle, who, word, self.rung] {
                    note(self.pci, note::WOKE, value);
                }
                true
            }
        }
    }

    /// A limit move up from `held` to `failed` did not arrive and the way back to `held` did:
    /// `UpFailures::failed_up` lowers the ceiling (or stops the moves up), `LIMIT_CEILING`,
    /// and one kernel warning per event (`nv_rs_gp100_limit_log`: 1 the failed move up,
    /// 2 the lowered ceiling, 3 the moves up stopped), in MHz as nvidia-smi shows them.
    #[inline(never)]
    fn lower_ceiling(&mut self, plan: &Plan, held: usize, failed: usize) {
        let after = self.up_failures.failed_up(plan, held, failed, now_ms());
        let lowered = self.up_failures.ceiling(self.plan_rung as usize);
        let count = match after {
            gp100_app_clock::AfterUpFailure::Stopped => self.up_failures.failures(),
            gp100_app_clock::AfterUpFailure::Lowered(_) => 0,
        };
        for value in [failed as u32, held as u32, lowered as u32, count] {
            note(self.pci, note::LIMIT_CEILING, value);
        }
        let mhz = |rung: usize| {
            plan.rungs.get(rung).map_or(0, |rung| gp100_app_clock::shown_khz(rung.clocks[0]) / 1000)
        };
        let (asked, now) = (mhz(failed), mhz(held));
        unsafe {
            nv_rs_gp100_limit_log(self.pci, 1, asked, now, 0);
            match after {
                gp100_app_clock::AfterUpFailure::Lowered(_) => {
                    nv_rs_gp100_limit_log(self.pci, 2, asked, now, mhz(lowered));
                }
                gp100_app_clock::AfterUpFailure::Stopped => {
                    nv_rs_gp100_limit_log(self.pci, 3, asked, now, count);
                }
            }
        }
    }

    /// `gp100_app_clock::COOLDOWN_MS` after a failure: the lowered ceiling lifts
    /// (`UpFailures::expire`) and the blocked rung is tried again (`Blocked::expired`), each
    /// noted once (`LIMIT_EXPIRED`).
    #[inline(never)]
    fn expire_limits(&mut self) {
        let now = now_ms();
        if let Some(lifted) = self.up_failures.expire(now) {
            for value in [1, lifted as u32, self.up_failures.failures()] {
                note(self.pci, note::LIMIT_EXPIRED, value);
            }
        }
        if let Some(blocked) = self.limit_blocked.filter(|blocked| blocked.expired(now)) {
            self.limit_blocked = None;
            for value in [2, blocked.rung as u32, self.up_failures.failures()] {
                note(self.pci, note::LIMIT_EXPIRED, value);
            }
        }
    }

    /// A limit move down from `held` to `failed` did not arrive and the way back to `held` did
    /// (the failed rung is blocked by the caller): one kernel warning (`nv_rs_gp100_limit_log`
    /// 4); when it was the idle drop, idle clocks end for this hold (`IDLE_OFF` reason 3,
    /// warning 5).
    #[inline(never)]
    fn failed_down(&mut self, plan: &Plan, held: usize, failed: usize, idle: bool) {
        let mhz = |rung: usize| {
            plan.rungs.get(rung).map_or(0, |rung| gp100_app_clock::shown_khz(rung.clocks[0]) / 1000)
        };
        let (asked, now) = (mhz(failed), mhz(held));
        if idle && failed == 0 {
            self.idle_off(3, failed as u32);
            self.idle_watch = IdleWatch::NEW;
            unsafe { nv_rs_gp100_limit_log(self.pci, 5, asked, now, 0) };
        } else {
            unsafe { nv_rs_gp100_limit_log(self.pci, 4, asked, now, 0) };
        }
    }

    /// `gp100_pwr_cap`: one governor tick (`gp100_power_cap::Governor::tick`) with the power
    /// limit in force (`cap_mw`, `active_cap` of `nvidia-smi -pl`) and this second's reading
    /// (`pmgr_power`), from `Gp100Hold::power` under the node lock, once a second while the plan
    /// holds. The governor only sets the ceiling `follow_limit` uses on the next tick; every
    /// decision is noted (`POWER_CAP`), engaging, releasing, the floor and a lost reading also
    /// get a kernel line (`nv_rs_gp100_cap_log`).
    pub(crate) fn cap_tick(&mut self, cap_mw: Option<u32>, reading_mw: Option<u32>) {
        let Some(plan) = self.plan else {
            return;
        };
        if !self.cap_on || !self.holding || self.plan_rung == NO_RUNG || self.rung == NO_RUNG {
            return;
        }
        self.up_failures.follow(self.clock_limit);
        let ceiling = self.up_failures.ceiling(self.plan_rung as usize);
        let input = gp100_power_cap::Input {
            cap_mw,
            reading_mw,
            held: self.rung as usize,
            free: gp100_app_clock::target_rung(plan.rungs, ceiling, self.clock_limit, false),
            floor: gp100_app_clock::floor_rung(plan.rungs),
            settled: !self.watching() && !self.tripped(),
        };
        let engaged = self.governor.ceiling().is_none();
        let decision = self.governor.tick(input);
        let mhz = |rung: usize| {
            plan.rungs.get(rung).map_or(0, |rung| gp100_app_clock::shown_khz(rung.clocks[0]) / 1000)
        };
        let none = u32::MAX;
        let cap = cap_mw.unwrap_or(0);
        let (kind, mean, from, to, line) = match decision {
            gp100_power_cap::Decision::None => return,
            gp100_power_cap::Decision::Down { from, to, mean_mw } => {
                (1, mean_mw, from as u32, to as u32, engaged.then(|| (1, mhz(to))))
            }
            gp100_power_cap::Decision::Up { from, to, mean_mw } => {
                (2, mean_mw, from as u32, to as u32, None)
            }
            gp100_power_cap::Decision::Released { mean_mw } => {
                (3, mean_mw, self.rung, none, Some((3, 0)))
            }
            gp100_power_cap::Decision::Floor { rung, mean_mw } => {
                (4, mean_mw, rung as u32, rung as u32, Some((4, mhz(rung))))
            }
            gp100_power_cap::Decision::Lost { ceiling } => {
                let to = ceiling.map_or(none, |rung| rung as u32);
                (5, 0, self.rung, to, Some((5, ceiling.map_or(0, mhz))))
            }
        };
        for value in [kind, mean, cap, from, to] {
            note(self.pci, note::POWER_CAP, value);
        }
        if let Some((event, clock)) = line {
            unsafe { nv_rs_gp100_cap_log(self.pci, event, cap, mean, clock) };
        }
    }

    /// The thermal ceiling (`gp100_thermal::Ceiling`): one reading of the GPU temperature
    /// sensor, once a second from the park loop while the plan holds. Read only, without the
    /// node lock or the register lock (as `publish_temperature_only`), so a busy ioctl stream
    /// cannot starve it; only the move it asks for waits for the next hold tick
    /// (`follow_limit`). Every change is noted (`THERMAL`) with a kernel line.
    #[inline(never)]
    pub(crate) fn thermal_tick(&mut self) {
        let Some(plan) = self.plan else {
            return;
        };
        if !self.holding || self.rung == NO_RUNG {
            return;
        }
        let mut raw = 0u32;
        let read =
            unsafe { nv_rs_pci_read32(self.pci, u64::from(gp100_thermal::SENSOR), &mut raw) };
        let celsius = (read == 0)
            .then_some(raw)
            .and_then(nv_rs_core::gpu::hwmon_telemetry::sensor_celsius);
        let decision = self.thermal.reading(celsius, now_ms());
        let floor = gp100_app_clock::floor_rung(plan.rungs);
        let threshold = self.thermal.threshold();
        let (kind, shown, ceiling, line) = match decision {
            gp100_thermal::Decision::None => return,
            gp100_thermal::Decision::Engaged { celsius } => {
                let mhz = plan.rungs.get(floor).map_or(0, |rung| rung.clocks[0] / 2000);
                (1, celsius, floor as u32, Some((9, celsius, mhz)))
            }
            gp100_thermal::Decision::Released { celsius, ms, .. } => {
                let seconds = (ms / 1000).min(u64::from(u32::MAX)) as u32;
                (2, celsius, u32::MAX, Some((10, celsius, seconds)))
            }
            gp100_thermal::Decision::Lost => (3, u32::MAX, u32::MAX, None),
        };
        for value in [kind, shown, threshold, self.rung, ceiling] {
            note(self.pci, note::THERMAL, value);
        }
        if let Some((event, a, c)) = line {
            unsafe { nv_rs_gp100_limit_log(self.pci, event, a, threshold, c) };
        }
    }

    /// `gp100_util`: utilization.gpu from the PMU idle counters, once a second while the plan
    /// holds, under the register lock (`Gp100Hold::utilization`). The first call programs the
    /// counters with stock's 15 writes (`gp100_replay::PMU_IDLE`, PMU registers only) and sets
    /// the unused counter 2 to count every cycle (the reference); every call reads counters 2,
    /// 1, 3..7 (reads only). Returns utilization.gpu and utilization.memory in percent; None
    /// while off, before the second read, after a failed read, or when the reference counter
    /// did not count.
    pub(crate) fn util_tick(&mut self, guard: &mut LockedGpuRegisters) -> Option<(u32, u32)> {
        if !self.util_on || !self.holding || self.tripped() {
            return None;
        }
        if !self.util.programmed {
            self.util.programmed = true;
            let written = gp100_replay::PMU_IDLE
                .iter()
                .filter(|&&(register, value)| guard.write(register, value).is_ok())
                .count();
            // The reference: counter 2 counts every cycle. Stock leaves it unused; it is set
            // only when it reads unused or ours (`gp100_util::reference_control`).
            let reference = gp100_util::ctrl_register(gp100_util::REFERENCE);
            let before = guard
                .read(reference)
                .ok()
                .filter(|&value| !gp100_idle::not_a_value(value));
            let set = before
                .and_then(gp100_util::reference_control)
                .is_some_and(|value| guard.write(reference, value).is_ok());
            note(self.pci, note::UTIL, 0xffff_fffe);
            note(
                self.pci,
                note::UTIL,
                gp100_util::setup_note(written as u32, set, before),
            );
        }
        let mut counts = [0u32; 7];
        let mut ok = true;
        for (slot, &counter) in counts.iter_mut().zip(&gp100_util::COUNTERS) {
            match guard.read(gp100_util::count_register(counter)) {
                Ok(value) if !gp100_idle::not_a_value(value) => *slot = value,
                _ => ok = false,
            }
        }
        let deltas = self
            .util
            .read(ok.then_some(counts), LinuxClock.monotonic_ns())?;
        let pct = gp100_util::gpu_pct(&deltas);
        if self.util.noted() {
            note(self.pci, note::UTIL, pct.unwrap_or(u32::MAX));
            for delta in deltas {
                note(self.pci, note::UTIL, delta);
            }
            note(self.pci, note::UTIL, self.util.seconds);
        }
        Some((pct?, gp100_util::mem_pct(&deltas)?))
    }

    /// Idle clocks off for this hold (`IDLE_OFF`, once).
    fn idle_off(&mut self, reason: u32, value: u32) {
        self.idle_after_ms = 0;
        if !self.idle_off_noted {
            self.idle_off_noted = true;
            note(self.pci, note::IDLE_OFF, reason);
            note(self.pci, note::IDLE_OFF, value);
        }
    }

    /// The application clock limit, from `hold_tick` (node lock held), with the plan only: the
    /// rung to hold is `gp100_app_clock::limit_rung` of the limit, at most the rung the climb
    /// held (`plan_rung`). When it is not the rung held, one move straight to it through
    /// `rung_move` with `Plan::check_limit_jump` (every limit of the plan's own moves, the
    /// voltage first up, the clocks first down, the arrival watch and the rails read-back).
    /// What follows is `gp100_app_clock::after_limit_move`:
    /// - arrived: that rung is held;
    /// - refused unsent (nothing set): the rung held stays held, and that rung is not tried
    ///   again until the limit changes (`limit_blocked`);
    /// - a move up sent but not arrived, or rails not at the targets: one checked move back
    ///   to the rung held before, clocks first, as the plan's stage 2 does (`LIMIT_BACK`);
    ///   arrived, that rung is held and the failed rung blocked until the limit changes;
    ///   otherwise the failure path, `release`, from where the card is
    ///   (`rung_after_failed_back`);
    /// - a move down whose clock did not arrive (clocks first: its voltage was not sent yet):
    ///   one checked move back to the rung held before (voltage first, the voltage still
    ///   there), held when it arrives, the failed rung blocked until the limit changes, nothing
    ///   lowered (`failed_down`; a failed idle drop also ends idle clocks for this hold);
    ///   a failed way back takes the failure path, `release`;
    /// - a move down whose rails did not read back (its voltage request was sent): the
    ///   failure path, `release` (walk down to rung 0 in one move, clocks first; the hold ends);
    /// - an error (a register read failed, the guard latched): a latch is left to the caller
    ///   (`end_tripped`), anything else walks down (`release`).
    ///
    /// The node lock is held only for the requests: a move whose clock has not arrived at the
    /// first sample (`move_begin`) is watched by the following ticks and polls, one sample
    /// each (`watch_step`), and ends there (its voltage request when the clocks went first,
    /// the rails, the way back); no other limit move starts meanwhile.
    ///
    /// Nothing moves while the controllers are on (`gp100_pmu_ctrl`), without a ready
    /// transport, or with a stopped one (`LIMIT_SKIPPED`, once per reason and rung).
    #[inline(never)]
    fn follow_limit(&mut self, aperture: &mut Aperture<'_>) {
        let Some(plan) = self.plan else {
            return;
        };
        if self.plan_rung == NO_RUNG || self.rung == NO_RUNG || self.watching() {
            return;
        }
        let (from, ceiling) = (self.rung as usize, self.plan_rung as usize);
        // Failed moves up lower the ceiling until the application clock limit changes; after
        // `MAX_UP_FAILURES` nothing moves up, and idle does not drop the card either (it could
        // not come back).
        self.up_failures.follow(self.clock_limit);
        self.expire_limits();
        let stopped = self.up_failures.stopped();
        // The lower of the application clock limit and, while idle, rung 0's clock.
        let idle = self.idle_watch.idle() && !stopped;
        let target = gp100_idle::target_limit(self.clock_limit, idle, plan.rungs[0].clocks[0]);
        // The power cap governor's ceiling too (`gp100_pwr_cap`), never above the others, and
        // the thermal ceiling (`gp100_thermal`: the floor rung while hot).
        let lowered = self.governor.apply(self.up_failures.ceiling(ceiling));
        let lowered = self.thermal.apply(lowered, gp100_app_clock::floor_rung(plan.rungs));
        // Not below the floor rung (`LIMIT_FLOOR_KHZ`), except for the idle drop.
        let to = gp100_app_clock::target_rung(plan.rungs, lowered, target, idle);
        if stopped && to > from {
            return;
        }
        // The point the card is at; a rung that is not in the plan's table moves nowhere.
        let Some(at) = plan.point(from) else {
            return;
        };
        let limit = self.clock_limit;
        if self.limit_blocked.is_some_and(|blocked| !blocked.holds(limit)) {
            self.limit_blocked = None;
        }
        if to == from {
            self.limit_skipped = 0;
            return;
        }
        if self.limit_blocked.is_some_and(|blocked| blocked.blocks(to, limit)) {
            return;
        }
        let skip = if self.ctrl_on {
            Some(1)
        } else if self.transport.is_null() {
            Some(2)
        } else {
            let transport = unsafe { &*self.transport };
            (!transport.is_ready() || transport.has_failed()).then_some(2)
        };
        let raw = match skip {
            Some(_) => core::ptr::null_mut(),
            None => unsafe { nv_rs_rom_buffer_alloc(gp100_replay::MAX_REQUEST) }.cast::<u8>(),
        };
        if raw.is_null() {
            let reason = skip.unwrap_or(3);
            let key = reason << 16 | to as u32;
            if self.limit_skipped != key {
                self.limit_skipped = key;
                for value in [reason, from as u32, to as u32] {
                    note(self.pci, note::LIMIT_SKIPPED, value);
                }
            }
            return;
        }
        self.limit_skipped = 0;
        let to_khz = plan.rungs.get(to).map_or(0, |rung| rung.clocks[0]);
        let shown = target.unwrap_or(u32::MAX);
        for value in [shown, from as u32, to as u32, ceiling as u32, to_khz] {
            note(self.pci, note::LIMIT_MOVE, value);
        }
        let leg = LimitLeg {
            leg: Leg::Limit,
            from,
            to,
            ceiling,
            limit,
            idle,
        };
        let started_ns = LinuxClock.monotonic_ns();
        if self.leg_begin(aperture, &plan, leg, &at, started_ns, raw) {
            self.release(aperture, HoldEnd::Failure);
        }
    }

    /// Begins one leg of a limit change (`move_begin` with `MoveCheck::Limit`), `at` the point
    /// the card is at, with the request buffer `raw` (freed here when the leg ends, kept with
    /// the watch otherwise). A move whose clock has not arrived at the first sample goes on in
    /// the hold's ticks and polls (`watch_buffer`, `watch_step`); the node lock is free between
    /// them. True when the failure path (`release`) is to follow.
    #[inline(never)]
    fn leg_begin(
        &mut self,
        aperture: &mut Aperture<'_>,
        plan: &Plan,
        leg: LimitLeg,
        at: &point::Point,
        started_ns: u64,
        raw: *mut u8,
    ) -> bool {
        let transport = unsafe { &mut *self.transport };
        let buffer = unsafe { &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>() };
        let mut summary = Summary::default();
        let check = MoveCheck::Limit {
            ceiling: leg.ceiling,
        };
        let (from, to) = leg.rungs();
        let rungs = plan.rungs;
        let begun = self.move_begin(
            aperture,
            transport,
            buffer,
            rungs,
            Some(from),
            to,
            at,
            check,
            &mut summary,
        );
        let (end, point) = match begun {
            Ok(Begun::Watch) => {
                self.watch_leg = leg;
                self.watch_started_ns = started_ns;
                self.watch_buffer = raw;
                return false;
            }
            Ok(Begun::Done(moved)) => leg_end(moved),
            Err(_) => (LegEnd::Error { tripped: self.tripped() }, None),
        };
        self.leg_ended(aperture, plan, leg, end, point, started_ns, raw)
    }

    /// The end of a leg (`gp100_move_watch::after_leg`): the rung, the blocked rung, the
    /// ceiling or `failed_down`, `LIMIT_DONE` or `LIMIT_BACK`, then the way back (`leg_begin`)
    /// when it follows. Frees the request buffer unless the way back keeps it. True when the
    /// failure path (`release`) is to follow.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn leg_ended(
        &mut self,
        aperture: &mut Aperture<'_>,
        plan: &Plan,
        leg: LimitLeg,
        end: LegEnd,
        point: Option<point::Point>,
        started_ns: u64,
        raw: *mut u8,
    ) -> bool {
        let AfterLeg { rung, code, then } = move_watch::after_leg(leg, end);
        if let Some(rung) = rung {
            self.rung = rung as u32;
        }
        self.rung_known = end.rung_known(self.rung_known);
        let (from, to) = (leg.from, leg.to);
        let blocked = gp100_app_clock::Blocked {
            rung: to,
            limit: leg.limit,
            at_ms: now_ms(),
        };
        match then {
            Then::ArrivedUp => self.up_failures.arrived_up(),
            Then::Block => self.limit_blocked = Some(blocked),
            Then::BackHeld => {
                self.limit_blocked = Some(blocked);
                if to > from {
                    self.lower_ceiling(plan, from, to);
                } else {
                    self.failed_down(plan, from, to, leg.idle);
                }
            }
            Then::Hold | Then::HeldLow | Then::Back | Then::Release | Then::Tripped => {}
        }
        let code_note = match leg.leg {
            Leg::Limit => note::LIMIT_DONE,
            Leg::Back => note::LIMIT_BACK,
        };
        for value in [to as u32, code, elapsed_ms(started_ns), self.rung] {
            note(self.pci, code_note, value);
        }
        // A verified idle move down to rung 0 (clocks arrived, rails read back): the guard's
        // pace may go slow (`gp100_pmu_guard_idle_ms`).
        let idle_arrival = leg.leg == Leg::Limit
            && leg.idle
            && to == 0
            && to < from
            && matches!(end, LegEnd::Arrived)
            && then == Then::Hold;
        if idle_arrival {
            self.pace_idle();
        }
        if let (Then::Back, Some(point)) = (then, point) {
            // Sent: the card is taken as at `to` until the way back arrives.
            return self.leg_begin(aperture, plan, leg.back(), &point, started_ns, raw);
        }
        unsafe { nv_rs_rom_buffer_free(raw.cast()) };
        then == Then::Release
    }

    /// The limit move in its watch (`watch_buffer`), from a hold tick or poll (node lock
    /// held): the next sample when due (`Watch::due`); when the watch ends, the end of the move
    /// (`move_end`) and of its leg (`leg_ended`, which may begin the way back). A stopped
    /// transport ends the move as an error. True when the failure path (`release`) is to
    /// follow.
    #[inline(never)]
    fn watch_step(&mut self, aperture: &mut Aperture<'_>) -> bool {
        if !self.watching() || !self.pending.watch.due(now_ms()) {
            return false;
        }
        let (leg, started_ns, raw) = (self.watch_leg, self.watch_started_ns, self.watch_buffer);
        self.watch_buffer = core::ptr::null_mut();
        let Some(plan) = self.plan else {
            // Not reached: a limit move needs the plan.
            unsafe { nv_rs_rom_buffer_free(raw.cast()) };
            return true;
        };
        let usable = !self.transport.is_null() && {
            let transport = unsafe { &*self.transport };
            transport.is_ready() && !transport.has_failed()
        };
        if !usable {
            let end = LegEnd::Error {
                tripped: self.tripped(),
            };
            return self.leg_ended(aperture, &plan, leg, end, None, started_ns, raw);
        }
        let transport = unsafe { &mut *self.transport };
        let buffer = unsafe { &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>() };
        let mut summary = Summary::default();
        let ended = match self.move_sample(aperture, transport, buffer, &mut summary) {
            Ok(Step::Wait) => {
                self.watch_buffer = raw;
                return false;
            }
            Ok(step) => {
                let arrived = step == Step::Arrived;
                self.move_end(aperture, transport, buffer, arrived, &mut summary)
            }
            Err(error) => Err(error),
        };
        let (end, point) = match ended {
            Ok(moved) => leg_end(moved),
            Err(_) => (
                LegEnd::Error {
                    tripped: self.tripped(),
                },
                None,
            ),
        };
        self.leg_ended(aperture, &plan, leg, end, point, started_ns, raw)
    }

    /// A limit move is in its watch (`watch_step`).
    pub(crate) fn watching(&self) -> bool {
        !self.watch_buffer.is_null()
    }

    /// The limit move in its watch ends as an error (`LIMIT_DONE` or `LIMIT_BACK` 4): the
    /// guard check before the hold tick's work failed, as a failed check inside the watch did.
    /// What follows (`end_tripped`, `release`) is the tick's.
    fn watch_failed(&mut self, aperture: &mut Aperture<'_>) {
        if !self.watching() {
            return;
        }
        let (leg, started_ns, raw) = (self.watch_leg, self.watch_started_ns, self.watch_buffer);
        self.watch_buffer = core::ptr::null_mut();
        let Some(plan) = self.plan else {
            unsafe { nv_rs_rom_buffer_free(raw.cast()) };
            return;
        };
        let end = LegEnd::Error {
            tripped: self.tripped(),
        };
        let _ = self.leg_ended(aperture, &plan, leg, end, None, started_ns, raw);
    }

    /// The hold ends while a limit move is watched (teardown): the move goes on to its end in
    /// one piece, as it did before it was spread over the ticks (samples every
    /// `ARRIVAL_GAP_MS`, the guard checked on every pass of the dwell), with its way back when
    /// it fails, so that the walk down starts from a rung the card is known to be at.
    #[inline(never)]
    fn settle_watch(&mut self, aperture: &mut Aperture<'_>) {
        while self.watching() {
            if self.dwell(aperture, ladder::ARRIVAL_GAP_MS).is_err() {
                self.watch_failed(aperture);
                return;
            }
            // The failure path is the walk down that follows anyway.
            let _ = self.watch_step(aperture);
        }
    }

    /// Controllers-on mode, right after the hold starts (`HOLD`): when `gp100_ladder::
    /// ctrl_allowed`, stock's #134 (a2 x4) then #136 (a2 x0), in stock's order. Either one not
    /// answering 0 switches them off again at once (`ctrl_stop`). Nothing else is sent; the
    /// firmware then steps the regulators by itself, one 6.25 mV step per 100 ms period while
    /// the slowest GPC is below its clock, within its own limits and the guard's window. So
    /// never on a stage held low (`stage_low`, `STAGE_HELD_LOW`): its GPC is below its clock,
    /// and the stage is held at its own voltage.
    #[inline(never)]
    fn ctrl_start(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        stage_low: bool,
    ) -> Result<(), i32> {
        let allowed = ladder::ctrl_allowed(self.ctrl, self.plan.as_ref(), self.rung as usize);
        let allowed = match allowed {
            Ok(true) if stage_low => Err(CtrlRefused::HeldLow),
            Ok(true) if !transport.is_ready() || transport.has_failed() => {
                Err(CtrlRefused::Transport)
            }
            other => other,
        };
        if allowed == Ok(false) {
            return Ok(());
        }
        let mut status = [u32::MAX; 2];
        if allowed.is_ok() {
            let mut summary = Summary::default();
            let loads = [point::ControllerLoad::ResumeHold, point::ControllerLoad::Start];
            for (slot, load) in loads.into_iter().enumerate() {
                let bytes = point::controller_load(load, buffer).unwrap_or(0);
                let request = &mut buffer[..bytes];
                let stock = load.fields().2;
                status[slot] =
                    self.point_send(aperture, transport, request, stock, true, &mut summary)?;
                if status[slot] != 0 {
                    break;
                }
            }
        }
        let refused = allowed.err().map_or(0, |refused| refused as u32);
        let (cap, floor) = (self.window.pwm_cap(), self.window.vid_floor());
        for value in [self.ctrl_parameter, refused, status[0], status[1], cap, floor] {
            note(self.pci, note::CTRL_ON, value);
        }
        if status == [0, 0] {
            self.ctrl_on = true;
        } else if status[0] != u32::MAX {
            // #134 went out: switch off again as at the end.
            self.ctrl_on = true;
            self.ctrl_stop(aperture, transport, buffer)?;
        }
        Ok(())
    }

    /// Controllers off before the way down (or after a failed start): stock's #128 (a0 x4, the
    /// request stock sends before every change) then #166 (a0 x0, stock's last), then up to
    /// `CTRL_SETTLE_MS` for both regulators to read the held targets (`CTRL_OFF`). The caller
    /// goes on in every case: not back is noted and the way down sets rung 0's targets.
    #[inline(never)]
    fn ctrl_stop(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
    ) -> Result<(), i32> {
        if !self.ctrl_on {
            return Ok(());
        }
        self.ctrl_on = false;
        let mut status = [u32::MAX; 2];
        let mut summary = Summary::default();
        let loads = [point::ControllerLoad::HoldOn, point::ControllerLoad::Stop];
        for (slot, load) in loads.into_iter().enumerate() {
            if !transport.is_ready() || transport.has_failed() {
                break;
            }
            let bytes = point::controller_load(load, buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            let stock = load.fields().2;
            status[slot] =
                self.point_send(aperture, transport, request, stock, true, &mut summary)?;
        }
        let want = self.held_point().map_or([0; point::RAILS], |held| {
            held.rails.map(|rail| rail.target_uv)
        });
        let started = LinuxClock.monotonic_ns();
        let mut now = [0u32; point::RAILS];
        let settled = loop {
            if let Ok(rails) = host_rails(aperture.guard) {
                now = rails;
                if rails == want {
                    break true;
                }
            }
            if elapsed_ms(started) >= ladder::CTRL_SETTLE_MS {
                break false;
            }
            self.dwell(aperture, ladder::CTRL_SETTLE_GAP_MS)?;
        };
        let waited = elapsed_ms(started);
        let head = [status[0], status[1], u32::from(settled), waited];
        for value in head.into_iter().chain(now).chain(want) {
            note(self.pci, note::CTRL_OFF, value);
        }
        Ok(())
    }

    /// `gp100_pmu_hub`: right after the plan's first point arrived, the host clock divider
    /// goes from `HUB_IDLE` (405 MHz) to `HUB_P0` (648 MHz) as stock's host does, only if it
    /// reads exactly `HUB_IDLE` (`HUB_ON`). A read back that is not `HUB_P0` puts `HUB_IDLE`
    /// back at once (`HUB_OFF`), and the climb goes on without.
    fn hub_raise(&mut self, guard: &mut LockedGpuRegisters) {
        let refused = match Hub::from_parameter(self.hub_parameter) {
            Some(Hub::Off) => return,
            Some(Hub::On) => None,
            None => Some(5),
        };
        if self.hub_written {
            return;
        }
        let pci = self.pci;
        let read = guard.read(ladder::HUB_REGISTER).ok();
        let (mut written, mut readback, mut code) = (0, 0, refused.unwrap_or(0));
        if refused.is_none() {
            match ladder::hub_raise(read) {
                Ok(word) => {
                    self.hub_written = true;
                    if guard.write(ladder::HUB_REGISTER, word).is_err() {
                        code = HubRefused::WriteFailed as u32;
                    } else {
                        written = word;
                        let back = guard.read(ladder::HUB_REGISTER).ok();
                        readback = back.unwrap_or(u32::MAX);
                        if ladder::hub_checked(back).is_some() {
                            code = HubRefused::ReadBack as u32;
                        }
                    }
                }
                Err(refused) => code = refused as u32,
            }
        }
        for value in [read.unwrap_or(u32::MAX), written, readback, code] {
            note(pci, note::HUB_ON, value);
        }
        if code == HubRefused::ReadBack as u32 || code == HubRefused::WriteFailed as u32 {
            let at_once = code == HubRefused::ReadBack as u32;
            self.hub_put_back(guard, hub_at::AT_ONCE, at_once);
        }
    }

    /// Every way out: `HUB_IDLE` back into the divider if and only if this driver wrote
    /// `HUB_P0` and it still reads `HUB_P0` (`HUB_OFF`). A plain host write; it does not need
    /// the PMU or the transport.
    fn hub_restore(&mut self, guard: &mut LockedGpuRegisters, at: u32) {
        if self.hub_written {
            self.hub_put_back(guard, at, false);
        }
    }

    /// `at_once`: after a bad read back or a failed write, `HUB_IDLE` goes back whatever the
    /// divider reads (`hub_checked`); otherwise only from `HUB_P0` (`hub_restore`).
    fn hub_put_back(&mut self, guard: &mut LockedGpuRegisters, at: u32, at_once: bool) {
        self.hub_written = false;
        let read = guard.read(ladder::HUB_REGISTER).ok();
        let word = if at_once {
            ladder::hub_checked(read)
        } else {
            ladder::hub_restore(true, read)
        };
        let (mut written, mut readback) = (0, 0);
        if let Some(word) = word {
            if guard.write(ladder::HUB_REGISTER, word).is_ok() {
                written = word;
            }
            readback = guard.read(ladder::HUB_REGISTER).unwrap_or(u32::MAX);
        }
        for value in [read.unwrap_or(u32::MAX), written, readback, at] {
            note(self.pci, note::HUB_OFF, value);
        }
    }

    /// The guard latched during the hold: the PMU is stopped, so nothing is sent (no way down)
    /// and the clock stays where it is until the next load. The regulators are at the kept
    /// setting, the voltage of that clock.
    fn end_tripped(&mut self, guard: &mut LockedGpuRegisters) {
        self.holding = false;
        // The regulators are at the kept setting (at least stock's first point, where stock
        // itself runs the divider at `HUB_P0`); putting it back is a plain host write.
        self.hub_restore(guard, hub_at::TRIP);
        // The PMU is stopped, so the controllers are too.
        self.ctrl_on = false;
        self.note_samples();
        let rung = self.rung as usize;
        if !self.transport.is_null() {
            unsafe { &mut *self.transport }.shut_down();
        }
        note(self.pci, note::HOLD_END, HoldEnd::Trip as u32);
        note(self.pci, note::HOLD_END, rung as u32);
        note(self.pci, note::HOLD_END, elapsed_ms(self.hold_ns));
        note(self.pci, note::HOLD_END, NO_RUNG);
        note(self.pci, note::HOLD_END, 0);
    }

    /// The point of the rung held (the plan's, or the ladder's with the margin).
    fn held_point(&self) -> Option<point::Point> {
        let held = self.rung as usize;
        match self.plan {
            Some(plan) => plan.point(held),
            None => self.card_ladder()?.get(held).map(|rung| rung.point_with(self.margin_uv)),
        }
    }

    /// Hold sampling (`gp100_pmu_sample`), from `hold_tick` (node lock held): when due, one
    /// clock counter request (0x1000) and one sensed-voltage request per rail, the requests
    /// the arrival check and the rails check send, then the host's VID and PWM registers.
    /// Nothing is set. The first request that fails ends the sample; it is not retried. A
    /// failed transport (a timeout) stops sampling for the rest of the hold. A guard trip
    /// inside a request is left to the caller (`tripped`).
    #[inline(never)]
    fn hold_sample(&mut self, aperture: &mut Aperture<'_>) {
        let now = elapsed_ms(self.hold_ns);
        if self.sample_parameter == 0 || self.transport.is_null() || !self.samples.due(now) {
            return;
        }
        // A sample is three kinds of PMU request, and every request but the PMGR status read
        // puts the guard's pace back at 1 ms until the next idle arrival (`pace_fast`). So at
        // the verified idle point with `gp100_pmu_guard_idle_ms` on nothing is sampled (the
        // sample stays due): otherwise the first sample, 2 s at most after the arrival, would
        // end the slow pace for the whole idle time.
        if self.guard.as_ref().is_some_and(Guard::idle_pace) {
            return;
        }
        let transport = unsafe { &mut *self.transport };
        if !transport.is_ready() || transport.has_failed() {
            self.samples.stopped = true;
            return;
        }
        let Some(held) = self.held_point() else {
            return;
        };
        let raw = unsafe { nv_rs_rom_buffer_alloc(gp100_replay::MAX_REQUEST) }.cast::<u8>();
        if raw.is_null() {
            return;
        }
        let buffer = unsafe { &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>() };
        self.samples.start(now);
        let started = LinuxClock.monotonic_ns();
        let sampled = self.sample_once(aperture, transport, buffer, held.clocks[0], now);
        unsafe { nv_rs_rom_buffer_free(raw.cast()) };
        let us = (LinuxClock.monotonic_ns().wrapping_sub(started) / 1000) as u32;
        self.samples.finish(!matches!(sampled, Ok(true)), us);
        if transport.has_failed() || !transport.is_ready() {
            self.samples.stopped = true;
        }
    }

    /// One sample (see `hold_sample`). Ok(true) when every request answered and every read
    /// worked.
    #[inline(never)]
    fn sample_once(
        &mut self,
        aperture: &mut Aperture<'_>,
        transport: &mut pmu_fbq::Transport,
        buffer: &mut [u8; gp100_replay::MAX_REQUEST],
        held_khz: u32,
        now: u32,
    ) -> Result<bool, i32> {
        let mut summary = Summary::default();
        let domain = point::DOMAINS[0];
        let bytes = point::sample_request(domain, buffer).unwrap_or(0);
        let request = &mut buffer[..bytes];
        if self.point_send(aperture, transport, request, 154, false, &mut summary)? != 0 {
            return Ok(false);
        }
        let khz = point::sample_khz(&buffer[..bytes], domain);
        if khz == 0 {
            return Ok(false);
        }
        let low = self.samples.clock(held_khz, khz, now);
        let edge = self.samples.low_edge(held_khz, khz);
        // The other three counters, information only: a failed read is counted, never an
        // error, and does not end the sample (a guard trip inside the request still does).
        for slot in self.samples.other_domains() {
            let Some(&domain) = point::DOMAINS.get(1 + slot) else {
                break;
            };
            let bytes = point::sample_request(domain, buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            let status = self.point_send(aperture, transport, request, 154, false, &mut summary)?;
            let khz = (status == 0).then(|| point::sample_khz(&buffer[..bytes], domain));
            self.samples.domain(slot, khz);
        }
        self.samples.domain_rounds = self.samples.domain_rounds.saturating_add(1);
        if self.samples.domain_rounds == 1 {
            self.note_domains(note::DOMAINS_FIRST);
        }
        let mut firmware = [0u32; point::RAILS];
        let mut complete = true;
        for (rail, value) in firmware.iter_mut().enumerate() {
            let bytes = point::rail_request(rail as u8, buffer).unwrap_or(0);
            let request = &mut buffer[..bytes];
            let stock = 21 + rail as u32;
            if self.point_send(aperture, transport, request, stock, false, &mut summary)? != 0 {
                complete = false;
                break;
            }
            *value = point::rail_uv(&buffer[..bytes]);
            self.samples.firmware[rail].feed(*value);
        }
        if complete {
            match host_rails(aperture.guard) {
                Ok(host) => {
                    self.samples.host[0].feed(host[0]);
                    self.samples.host[1].feed(host[1]);
                }
                Err(_) => complete = false,
            }
        }
        if low {
            for value in [now, khz, held_khz, firmware[0], firmware[1]] {
                note(self.pci, note::SAMPLE_LOW, value);
            }
        }
        if let Some(into) = edge {
            let temperature = gpu_temperature(aperture.guard);
            let values = [u32::from(into), now, khz, held_khz, temperature, self.samples.edges];
            for value in values {
                note(self.pci, note::SAMPLE_EDGE, value);
            }
        }
        Ok(complete)
    }

    /// `HOLD_SAMPLES` (see there), once per hold.
    fn note_samples(&mut self) {
        if self.samples_noted {
            return;
        }
        self.samples_noted = true;
        let s = &self.samples;
        let held = self.held_point().map_or(0, |point| point.clocks[0]);
        let head = [self.sample_parameter, s.started, s.failed, u32::from(s.stopped), held];
        let host = [s.host[0].min, s.host[0].max, s.host[1].min, s.host[1].max];
        let tail = [s.first_low_ms.unwrap_or(u32::MAX), s.longest_us, s.total_us];
        let values = head
            .into_iter()
            .chain(s.clock.values())
            .chain(s.firmware[0].values())
            .chain(s.firmware[1].values())
            .chain(host)
            .chain(tail);
        for value in values {
            note(self.pci, note::HOLD_SAMPLES, value);
        }
        self.note_domains(note::HOLD_DOMAINS);
    }

    /// `HOLD_DOMAINS` or `DOMAINS_FIRST` (see there).
    fn note_domains(&self, code: u32) {
        let targets = self.held_point().map_or([0; 4], |point| point.clocks);
        for value in self.samples.domain_values(targets) {
            note(self.pci, code, value);
        }
    }

    /// A guard trip stopped the PMU: the guard's callback (latched) or a process-context check
    /// (`trip`, which resets the PMU). Both put the regulators back to the kept setting.
    fn tripped(&self) -> bool {
        self.latched != 0 || !self.running
    }

    /// Ends a hold: walks down rung by rung to rung 0 with the firmware still running (teardown
    /// calls this before `stop`). With a stopped transport or a tripped guard nothing is sent.
    #[inline(never)]
    pub(crate) fn release(&mut self, aperture: &mut Aperture<'_>, reason: HoldEnd) {
        if !self.holding {
            return;
        }
        // The guard back at 1 ms before the walk down and the divider (each request is gated
        // again in `query_on`; the walk down goes on even if this fails: it only lowers).
        let _ = self.pace_fast();
        self.pace_done();
        // A limit move in its watch ends first (`settle_watch`).
        self.settle_watch(aperture);
        self.holding = false;
        self.note_samples();
        let held = self.rung as usize;
        let since = self.hold_ns;
        let rungs = self.card_ladder();
        let _ = self.check(aperture.guard, 16);
        let tripped = self.tripped();
        if self.transport.is_null() || tripped {
            let at = if tripped { hub_at::TRIP } else { hub_at::DOWN };
            self.hub_restore(aperture.guard, at);
            let reason = if tripped { HoldEnd::Trip } else { reason };
            note(self.pci, note::HOLD_END, reason as u32);
            note(self.pci, note::HOLD_END, held as u32);
            note(self.pci, note::HOLD_END, elapsed_ms(since));
            note(self.pci, note::HOLD_END, NO_RUNG);
            note(self.pci, note::HOLD_END, 0);
            self.stuck = !tripped && !(held == 0 && self.rung_known);
            return;
        }
        let transport = unsafe { &mut *self.transport };
        let (Some(rungs), true) = (rungs, transport.is_ready()) else {
            self.hub_restore(aperture.guard, hub_at::DOWN);
            transport.shut_down();
            self.end_hold(reason, held, since, held, false);
            return;
        };
        let raw = unsafe { nv_rs_rom_buffer_alloc(gp100_replay::MAX_REQUEST) }.cast::<u8>();
        if raw.is_null() {
            self.hub_restore(aperture.guard, hub_at::DOWN);
            transport.shut_down();
            self.end_hold(reason, held, since, held, false);
            return;
        }
        let buffer = unsafe { &mut *raw.cast::<[u8; gp100_replay::MAX_REQUEST]>() };
        let margin_uv = self.margin_uv;
        let at = match self.plan {
            Some(plan) => plan.point(held),
            None => rungs.get(held).map(|rung| rung.point_with(margin_uv)),
        }
        .unwrap_or_default();
        // Controllers-on mode: off first, so the firmware does not chase the way down.
        let walked = match self.ctrl_stop(aperture, transport, buffer) {
            Ok(()) => self.descend(aperture, transport, buffer, rungs, held, at),
            Err(error) => Err(error),
        };
        // Stock unloads PMGR after its last point (`gp100_pmgr`); a trip in it is seen below.
        if walked.is_ok() {
            let _ = self.pmgr_unload(aperture, transport, buffer);
        }
        unsafe { nv_rs_rom_buffer_free(raw.cast()) };
        // Stock puts the divider back after its last point, before the PMU stops.
        let at = if self.tripped() { hub_at::TRIP } else { hub_at::DOWN };
        self.hub_restore(aperture.guard, at);
        transport.shut_down();
        match walked {
            Ok((after, down)) => self.end_hold(reason, held, since, after, down),
            Err(_) => {
                // The guard latched or tripped during the walk (it stopped the PMU and put the
                // kept setting back), or a register access failed.
                let tripped = self.tripped();
                let reason = if tripped { HoldEnd::Trip } else { reason };
                note(self.pci, note::HOLD_END, reason as u32);
                note(self.pci, note::HOLD_END, held as u32);
                note(self.pci, note::HOLD_END, elapsed_ms(since));
                note(self.pci, note::HOLD_END, self.rung);
                note(self.pci, note::HOLD_END, 0);
                self.stuck = !tripped && !(self.rung == 0 && self.rung_known);
            }
        }
    }

    /// `ms` milliseconds with the guard checked on every pass (about 1 to 4 ms apart, as
    /// `watch`); nothing is sent.
    #[inline(never)]
    fn dwell(&mut self, aperture: &mut Aperture<'_>, ms: u32) -> Result<(), i32> {
        let started = LinuxClock.monotonic_ns();
        loop {
            self.check(aperture.guard, 15)?;
            if elapsed_ms(started) >= ms {
                return Ok(());
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    /// One member region: zero-filled except its stored bytes, written word by word with the
    /// watchdog every 1024 words.
    #[inline(never)]
    fn write_member(
        &mut self,
        aperture: &mut Aperture<'_>,
        member: &gp100_replay::Member<'_>,
    ) -> Result<(), i32> {
        let base = self.surface + u64::from(member.offset);
        let mut at = 0usize;
        while at < member.size as usize {
            aperture
                .write(base + at as u64, member.word(at))
                .map_err(|e| self.fail(15, e))?;
            at += 4;
            if (at / 4) % 1024 == 0 {
                self.check(aperture.guard, 15)?;
                if (at / 4) % 8192 == 0 {
                    unsafe { nv_rs_os_schedule_tick() };
                }
            }
        }
        self.check(aperture.guard, 15)
    }

    /// After a copy-out: CRC32 of the region the firmware filled, and its non-zero words; with
    /// `words` every one of them (`CURVE_AT`, `CURVE_WORD`).
    #[inline(never)]
    fn read_back(
        &mut self,
        aperture: &mut Aperture<'_>,
        member: &gp100_replay::Member<'_>,
        words: bool,
    ) -> Result<(), i32> {
        let base = self.surface + u64::from(member.offset);
        let mut crc = gp100_replay::Crc32::new();
        let mut nonzero = 0u32;
        let mut follows = usize::MAX;
        let mut at = 0usize;
        while at < member.size as usize {
            let value = aperture.read(base + at as u64).map_err(|e| self.fail(15, e))?;
            crc.update(&value.to_le_bytes());
            nonzero += u32::from(value != 0);
            if words && value != 0 {
                if at != follows {
                    note(self.pci, note::CURVE_AT, at as u32);
                }
                note(self.pci, note::CURVE_WORD, value);
                follows = at + 4;
            }
            at += 4;
            if (at / 4) % 1024 == 0 {
                self.check(aperture.guard, 15)?;
                if (at / 4) % 8192 == 0 {
                    unsafe { nv_rs_os_schedule_tick() };
                }
            }
        }
        note(self.pci, note::REPLAY_READBACK, crc.finish());
        note(self.pci, note::REPLAY_READBACK, nonzero);
        self.check(aperture.guard, 15)
    }

    /// Phase 11: the graphics falcons and the context self-test passed with the RTOS running.
    pub(crate) fn graphics_up(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        self.check(guard, 11)?;
        self.reached(11);
        Ok(())
    }

    /// Teardown and rollback, before the ACR unload: the guard retired, a last check (a trip
    /// restores the PWM but does not fail the teardown), then the PMU reset that stops the RTOS.
    /// Idempotent.
    #[inline(never)]
    pub(crate) fn stop(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        // The guard back at 1 ms first (best effort: teardown goes on either way, it only
        // stops the PMU and puts the divider back).
        let _ = self.pace_fast();
        self.pace_done();
        // Teardown: a divider still at this driver's `HUB_P0` goes back first (a plain host
        // write, whatever the PMU or the transport are doing).
        self.hub_restore(guard, hub_at::TEARDOWN);
        // The guard ends before the reset (after a guard trip the PMU is held in reset; the full
        // reset below makes it usable again for the ACR unload). A trip no check saw yet is
        // handled as `check` does: noted, both regulators restored once more.
        let bits = self.retire_guard();
        if bits != 0 && self.latched == 0 {
            self.latched = bits;
            note(self.pci, note::GUARD_LATCH, bits);
            note(self.pci, note::GUARD_LATCH, 12);
            // `latched` is set now, so `check` below no longer does this.
            self.pmgr_halted(guard, bits, 12);
            if bits & gp100_guard::state::TRIPPED != 0 {
                self.restore_rails(guard);
            }
        }
        if !self.running {
            return Ok(());
        }
        let _ = self.check(guard, 12);
        note(self.pci, note::STOP, guard.read(PMU + 0x100).unwrap_or(u32::MAX));
        if self.running {
            reset_pmu(guard)?;
            self.running = false;
        }
        note(self.pci, note::STOP, 1);
        let _ = self.check(guard, 12);
        self.reached(12);
        Ok(())
    }

    /// After the ACR unload: both regulators must equal the snapshot (PWM words, VID line
    /// registers and pins), or the kept setting while a clock above the first point's may still
    /// run (after a trip or a failed start: the PMU that could lower it is stopped); otherwise
    /// they are put back.
    #[inline(never)]
    pub(crate) fn finish(&mut self, guard: &mut LockedGpuRegisters) {
        self.hub_restore(guard, hub_at::TEARDOWN);
        if self.snapshot.is_none() {
            return;
        }
        let boot = self.window.boot();
        let to = self.way_back.at_end(boot);
        let equal = read_rails(guard, &self.window).is_ok_and(|now| {
            let now = &now[..self.window.watched().len()];
            self.window.verify(now, to) == 0 && self.window.pins(now, to) == 0
        });
        // A step 15 walk down that ended above rung 0 (transport dead or a move refused), or at
        // a rung 0 whose clock was never seen to arrive: the GPC clock may still be above the
        // boot clock, so the regulators stay at the voltage of the last rung asked for (stock's
        // own, within the guard window) instead of going back to the boot voltages under it. A
        // tripped guard already restored them.
        let leave = self.stuck && self.latched == 0;
        let end = match (equal, to == boot) {
            (true, true) => 1,
            _ if leave => 2,
            (true, false) => 3,
            (false, _) => 0,
        };
        note(self.pci, note::END_PWM, end);
        match end {
            1 => self.reached(13),
            0 => self.restore_rails_to(guard, to),
            _ => {}
        }
        self.snapshot = None;
    }
}

/// Which hard limits a move is checked against (`Rtos::rung_move`).
#[derive(Clone, Copy)]
enum MoveCheck {
    /// One rung up or down the ladder (`gp100_ladder::check_move_with`).
    Ladder,
    /// Between the plan's own rungs (`Plan::check_jump`).
    Plan,
    /// The application clock limit: from the rung held to any rung up to `ceiling`
    /// (`Plan::check_limit_jump`).
    Limit { ceiling: usize },
}

/// A move whose clock request went out and whose GPC clock is watched (`Rtos::move_begin`):
/// what its end needs (`Rtos::move_end`). Kept in place (`Rtos::pending`) and changed field
/// by field: it is larger than 64 bytes, and the kernel object must not call `memcpy`.
struct Pending {
    target: point::Point,
    order: point::Order,
    rung: usize,
    watch: move_watch::Watch,
    /// The held-low candidate and every sample of the watch (`gp100_held_low`).
    low: held_low::Low,
    /// The plan's move up to stage 1 as a held-low candidate (`gp100_held_low::Stage`;
    /// `Stage::NONE` for every other move).
    stage: held_low::Stage,
}

/// The first part of a move (`Rtos::move_begin`): over (refused, a request not answering 0,
/// or the clock arrived at the first sample), or in its watch (`Rtos::pending`).
enum Begun {
    Done(Moved),
    Watch,
}

/// What one move of the ladder did (`Rtos::rung_move`).
enum Moved {
    /// Sent, the counter arrived, both rails read back their targets.
    Arrived(point::Point),
    /// A setting request went out but something after it did not go as expected
    /// (`Outcome::NotArrived` or `Outcome::Rails`).
    Sent(point::Point, Outcome),
    /// Refused by the hard limits, or the sanity check did not answer 0: nothing set.
    NotSent,
    /// A move up whose clock stayed steady just under the rung, every request answered 0,
    /// both rails read back their targets: taken as arrived, held low (`gp100_held_low`).
    /// Only a limit move (`MoveCheck::Limit`) and the plan's move to stage 1 (`plan_climb`) end
    /// so; every other caller treats it as `Sent`.
    HeldLow(point::Point),
}

impl Moved {
    /// (the point the card is at, `at` when nothing was set; the outcome).
    fn outcome(self, at: point::Point) -> (point::Point, Outcome) {
        match self {
            Self::Arrived(point) => (point, Outcome::Arrived),
            Self::Sent(point, outcome) => (point, outcome),
            Self::NotSent => (at, Outcome::NotSent),
            Self::HeldLow(point) => (point, Outcome::NotArrived),
        }
    }
}

#[derive(Clone, Copy)]
enum Scan {
    Boot,
    Fill,
    Changed,
}

#[derive(Default)]
struct Summary {
    sent: u32,
    refused: u32,
    stopped: bool,
}

/// How `query_on` posts a request: the queue, the short-reply form (flag 2) and the status
/// (`NvStatus` value) that is not a refusal.
#[derive(Clone, Copy)]
struct Posting {
    queue: pmu_fbq::Queue,
    short: bool,
    expect: u32,
    /// The request can move a clock or a rail (every request unless it is known to be a pure
    /// status read): the guard's pace goes back to 1 ms first (`Rtos::pace_fast`).
    moves: bool,
    /// A PMGR request (`gp100_pmgr`): once it is in the queue, `Pmgr::posted`.
    pmgr: bool,
}

/// HPQ head/tail, LPQ head/tail, MSGQ head/tail (Nouveau gm200/gp102 PMU `cmdq {0x4a0, 0x4b0,
/// 4}`, `msgq {0x4c8, 0x4cc}`); unreadable registers as 0xffffffff.
fn read_queues(guard: &mut LockedGpuRegisters) -> [u32; 6] {
    let mut words = [u32::MAX; 6];
    for (word, register) in
        words
            .iter_mut()
            .zip([0x10_a4a0, 0x10_a4b0, 0x10_a4a4, 0x10_a4b4, MSGQ_HEAD, MSGQ_TAIL])
    {
        *word = guard.read(register).unwrap_or(u32::MAX);
    }
    words
}

fn word_at(bytes: &[u8], offset: usize) -> u32 {
    bytes
        .get(offset..offset + 4)
        .map_or(u32::MAX, |w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
}

/// A leg's end from its move: the outcome and the point the card is at when something was set.
fn leg_end(moved: Moved) -> (LegEnd, Option<point::Point>) {
    match moved {
        Moved::Arrived(point) => (LegEnd::Arrived, Some(point)),
        Moved::Sent(point, outcome) => (LegEnd::Sent(outcome), Some(point)),
        Moved::NotSent => (LegEnd::NotSent, None),
        Moved::HeldLow(point) => (LegEnd::HeldLow, Some(point)),
    }
}

/// The GPU temperature (°C) from the thermal sensor nvidia-smi and hwmon show (BAR0
/// `0x20400`, `hwmon_telemetry::sensor_celsius`), read only; u32::MAX when the read failed or
/// the value is not a temperature.
fn gpu_temperature(guard: &mut LockedGpuRegisters) -> u32 {
    guard
        .read(nv_rs_core::gpu::gp100_thermal::SENSOR)
        .ok()
        .and_then(nv_rs_core::gpu::hwmon_telemetry::sensor_celsius)
        .unwrap_or(u32::MAX)
}

/// The monotonic clock in ms (`gp100_move_watch::Watch`).
fn now_ms() -> u64 {
    LinuxClock.monotonic_ns() / 1_000_000
}

/// The index of the clock request in a point's triplet (`gp100_operating_point::triplet`).
fn clock_part(order: point::Order) -> usize {
    let parts = point::triplet(order);
    parts.iter().position(|part| part.0 == point::CLK_UNIT).unwrap_or(parts.len() - 1)
}

fn elapsed_ms(started: u64) -> u32 {
    (LinuxClock.monotonic_ns().wrapping_sub(started) / 1_000_000) as u32
}

/// The FBQ transport's provider for mode 2: registers through the lease, the RTOS surface
/// through PRAMIN, and the PWM watchdog in every wait pass (a trip is kept and the request
/// abandoned; `Rtos::bootstrap_graphics` then stops the PMU and restores the PWM).
struct FbqIo<'a, 'b> {
    aperture: &'a mut Aperture<'b>,
    surface: u64,
    pci: *mut c_void,
    /// The rails window (`Rtos::window`, in the RTOS storage, which outlives the provider).
    window: *const Window,
    tripped: Option<(Breach, Readings)>,
    /// The guard's latch: once set, every wait pass fails and nothing more is sent.
    latch: Latch,
    clock: LinuxClock,
}

const IO_ERROR: NvStatus = NvStatus(0xffff);
const REQUEST_NS: u64 = 2_000_000_000;
const BUS_FLUSH: u32 = 0x7_0000;

impl FbqIo<'_, '_> {
    /// One watchdog check; a trip is kept for the caller and ends the request.
    fn check(&mut self) -> Result<(), i32> {
        if self.tripped.is_some() || self.latch.latched() != 0 {
            return Err(-5);
        }
        // SAFETY: see `window`.
        let window = unsafe { &*self.window };
        let now = read_rails(self.aperture.guard, window)?;
        match window.check(&now[..window.watched().len()]) {
            None => Ok(()),
            Some(breach) => {
                self.tripped = Some((breach, now));
                Err(-5)
            }
        }
    }

    fn in_surface(offset: u32, bytes: usize) -> bool {
        offset % 4 == 0
            && bytes % 4 == 0
            && u64::from(offset) + bytes as u64 <= u64::from(SURFACE_BYTES)
    }
}

impl pmu_fbq::Io for FbqIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.aperture.guard.read(offset).map_err(|_| IO_ERROR)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.aperture.guard.write(offset, value).map_err(|_| IO_ERROR)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        if !Self::in_surface(offset, out.len()) {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        read_snapshot(self.aperture, self.surface + u64::from(offset), out).map_err(|_| IO_ERROR)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        if !Self::in_surface(offset, bytes.len()) {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(self.aperture, self.surface + u64::from(offset), bytes).map_err(|_| IO_ERROR)
    }

    /// Header, request and zeros written in place (no 0x800-byte element on the stack).
    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; pmu_fbq::REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let length = header.len() + request.len();
        if length > pmu_fbq::COMMAND_ELEMENT as usize
            || request.len() % 4 != 0
            || !Self::in_surface(offset, pmu_fbq::COMMAND_ELEMENT as usize)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        self.surface_write(offset, header)?;
        self.surface_write(offset + header.len() as u32, request)?;
        for remaining in (length as u32..pmu_fbq::COMMAND_ELEMENT).step_by(4) {
            let address = self.surface + u64::from(offset + remaining);
            self.aperture.write(address, 0).map_err(|_| IO_ERROR)?;
        }
        Ok(())
    }

    /// As `gp107_pmu`'s flush: drain the PRAMIN writes, then the GPU bus flush.
    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        self.aperture.read(self.surface).map_err(|_| IO_ERROR)?;
        self.write32(BUS_FLUSH, 1)?;
        wait_register(self.aperture.guard, BUS_FLUSH, |value| value & 3 == 0).map_err(|error| {
            if error == -110 {
                pmu_fbq::TIMEOUT
            } else {
                IO_ERROR
            }
        })
    }

    fn timeout_start(&mut self) -> Result<u64, NvStatus> {
        Ok(self.clock.monotonic_ns())
    }

    /// Every wait pass: the PWM watchdog first, then the deadline.
    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        if self.check().is_err() {
            return Err(IO_ERROR);
        }
        unsafe { nv_rs_os_schedule_tick() };
        Ok(if self.clock.monotonic_ns().wrapping_sub(*started) >= REQUEST_NS {
            pmu_fbq::TIMEOUT
        } else {
            NvStatus::OK
        })
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        Ok(self.read32(pmu_irq_service::IRQSTAT)?
            & (pmu_irq_service::BIT_MESSAGE
                | pmu_irq_service::BIT_HALT
                | pmu_irq_service::BIT_EXTERNAL_ERROR)
            != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        Ok(())
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        Ok(())
    }

    fn falcon_lookup(&mut self, _falcon: u32) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn event_time(&mut self) -> Result<u32, NvStatus> {
        Ok(self.clock.monotonic_ns() as u32)
    }

    /// Events are noted and not acted on (the RTOS has no other client here).
    fn event(
        &mut self,
        _handler: Option<&'static nv_rs_core::gpu::pmu_events::Handler>,
        message: &[u8; pmu_fbq::MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        note(
            self.pci,
            note::EVENT,
            u32::from(message[5]) << 8 | u32::from(message[6]),
        );
        Ok(NvStatus::OK)
    }
}
