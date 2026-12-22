//! GP100 (Tesla P100): GPU utilization from the PMU's hardware idle counters, read by the host
//! (module parameter `gp100_util`, report 41 part C), and the GPUMON utilization samples
//! nvidia-smi asks for (`0x20802096`, `NV2080_CTRL_CMD_PERF_GET_GPUMON_PERFMON_UTIL_SAMPLES_V2`).
//!
//! NVIDIA's driver gets utilization from its PMU performance monitor task (#15 perfmon INIT),
//! which halts NVIDIA's firmware under our plan (report 37 addendum B). The counters that task
//! reads are plain PMU registers: stock's host programs them (`gp100_replay::PMU_IDLE`, the same
//! 15 values on both cards at every start) and never reads them (work3 bar0: no host read of
//! `IDLE_COUNT`). Here the host programs them the same way and reads two counters once a
//! second instead of the task:
//! - counter 3, mask 0x380001 + `idle_mask_1` 0x700000, control busy: GR (bit 0) and the copy
//!   engines; nvgpu uses counter 3 for "GR and CE busy cycles" **[P, from memory]**. Run `cap1`:
//!   0 when idle, about 570 million counts a second under a compute load;
//! - counter 2, control always (`pwr_pmu_idle_ctrl_value_always_f`, 3): the reference, every
//!   cycle counted. nvgpu sets its counter 2 the same way "for exposing raw counter readings"
//!   **[P, from memory]**. Stock's set has no such counter (all seven are "busy"; its PMU task
//!   has its own time base), and counter 0, first taken as the reference, never counted in run
//!   `cap1` (mask 0x20 is never busy here). Stock leaves counter 2 unused: mask 0 and control 0
//!   read on our card under NVIDIA's driver while it computed (read-only look, 2026-12-05). So
//!   this is the one write here that stock does not make: `IDLE_CTRL(2)` = 3, made only when
//!   the register reads 0 (unused) or 3 (ours already) (`reference_control`).
//!
//! - counter 4, mask 0x80, control busy: taken as FB busy **[I]**. The driver's own V100 FB
//!   mask (`pmu_pmgr::IDLE_MASK_FB`) has the same bit, and under a steady compute load it
//!   counts 0.4 % of the cycles where NVIDIA's driver shows utilization.memory 0 %.
//!
//! utilization.gpu = 100 x delta(counter 3) / delta(counter 2), utilization.memory = 100 x
//! delta(counter 4) / delta(counter 2). The raw deltas of all seven counters read are noted for
//! the first seconds so that a run checks the reference.
//!
//! nvidia-smi reads both through `0x2080a097` (`PERF_GET_UTILIZATION_V2`), and on this board
//! it asks for domain 0x1000 (utilization.gpu) and 0x10 (utilization.memory), not for domain
//! 1 (recorded from nvidia-smi 580.178.04 on NVIDIA's driver, plain query and `dmon`; run
//! `util2`: the counters gave 99 % and nvidia-smi still showed 0 %). NVIDIA's answer on our
//! cards is in `rmapi::gpu` (`gp100_utilization_v2_extra`).

/// `NV_PPWR_PMU_IDLE_COUNT(i)` (nvgpu `pwr_pmu_idle_count_r`): 0x10a508 + 16 i, 31-bit count.
pub const IDLE_COUNT: u32 = 0x10_a508;
pub const IDLE_STRIDE: u32 = 16;
pub const COUNT_MASK: u32 = 0x7fff_ffff;
/// `NV_PPWR_PMU_IDLE_CTRL(i)` (nvgpu `pwr_pmu_idle_ctrl_r`): 0x10a50c + 16 i; 0 never, 2 busy,
/// 3 always.
pub const IDLE_CTRL: u32 = 0x10_a50c;
pub const CTRL_NEVER: u32 = 0;
pub const CTRL_ALWAYS: u32 = 3;
/// The reference counter: the one stock leaves unused.
pub const REFERENCE: u32 = 2;
/// The counters read, in order: the reference, then stock's 1, 3..7 (stock's counter 0 never
/// counts on this board and is not read).
pub const COUNTERS: [u32; 7] = [REFERENCE, 1, 3, 4, 5, 6, 7];
/// Index into `COUNTERS` of the reference (counter 2), of GR (counter 3) and of FB (counter 4).
pub const BASE: usize = 0;
pub const GR: usize = 2;
pub const MEM: usize = 3;

pub const fn count_register(counter: u32) -> u32 {
    IDLE_COUNT + IDLE_STRIDE * counter
}

pub const fn ctrl_register(counter: u32) -> u32 {
    IDLE_CTRL + IDLE_STRIDE * counter
}

/// What to write to the reference counter's control, from what it reads now: "always" when the
/// counter is unused or already ours, nothing when anything else has set it.
pub const fn reference_control(read: u32) -> Option<u32> {
    match read {
        CTRL_NEVER | CTRL_ALWAYS => Some(CTRL_ALWAYS),
        _ => None,
    }
}

/// The value noted once after the counters are set: stock's writes that went through (low
/// byte), bit 8 when the reference control was written, and what that control read before
/// (bits 16..24; 0xff not readable).
pub const fn setup_note(written: u32, reference_set: bool, reference_before: Option<u32>) -> u32 {
    let before = match reference_before {
        Some(value) if value < 0xff => value,
        _ => 0xff,
    };
    (written & 0xff) | ((reference_set as u32) << 8) | (before << 16)
}

/// Counts since the last read, masked to 31 bits (the counters wrap).
pub fn deltas(before: &[u32; 7], now: &[u32; 7]) -> [u32; 7] {
    let mut out = [0; 7];
    for (slot, (&old, &new)) in out.iter_mut().zip(before.iter().zip(now)) {
        *slot = new.wrapping_sub(old) & COUNT_MASK;
    }
    out
}

fn pct_of(deltas: &[u32; 7], counter: usize) -> Option<u32> {
    let base = u64::from(deltas[BASE]);
    if base == 0 {
        return None;
    }
    // to the nearest percent: a card that computes all the time reads 100, as on NVIDIA's driver
    let pct = (u64::from(deltas[counter]) * 100 + base / 2) / base;
    Some(pct.min(100) as u32)
}

/// utilization.gpu in percent from one second's deltas; None when the reference did not count.
pub fn gpu_pct(deltas: &[u32; 7]) -> Option<u32> {
    pct_of(deltas, GR)
}

/// utilization.memory in percent from one second's deltas; None when the reference did not
/// count.
pub fn mem_pct(deltas: &[u32; 7]) -> Option<u32> {
    pct_of(deltas, MEM)
}

/// The once-a-second reader's state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reader {
    /// The counters were programmed (`gp100_replay::PMU_IDLE`).
    pub programmed: bool,
    last: Option<[u32; 7]>,
    /// When `last` was read (monotonic ns).
    last_ns: u64,
    /// Seconds read so far (raw deltas are noted for the first `NOTED_S`).
    pub seconds: u32,
}

/// The longest time between two reads that still gives deltas: the reference counts about 570
/// million cycles a second (runs `util2`, `util3`), so its 31 bits wrap after 3.7 s. A read
/// later than this starts over (the ticks wait while a program start holds the node lock).
pub const MAX_GAP_NS: u64 = 3_000_000_000;

/// Seconds whose raw deltas are noted, then one in every `NOTE_EVERY_S`.
pub const NOTED_S: u32 = 10;
pub const NOTE_EVERY_S: u32 = 60;

impl Reader {
    pub const NEW: Self = Self {
        programmed: false,
        last: None,
        last_ns: 0,
        seconds: 0,
    };

    /// One read of the counters at `now_ns` (None for any that could not be read): the deltas
    /// since the previous read (None for the first read, after a failed one, or when the
    /// previous read is more than `MAX_GAP_NS` back: a counter may have wrapped).
    pub fn read(&mut self, now: Option<[u32; 7]>, now_ns: u64) -> Option<[u32; 7]> {
        let Some(now) = now else {
            self.last = None;
            return None;
        };
        let fresh = now_ns.saturating_sub(self.last_ns) <= MAX_GAP_NS;
        let out = self
            .last
            .filter(|_| fresh)
            .map(|before| deltas(&before, &now));
        self.last = Some(now);
        self.last_ns = now_ns;
        if out.is_some() {
            self.seconds = self.seconds.saturating_add(1);
        }
        out
    }

    /// Whether this second's raw deltas are noted.
    pub fn noted(&self) -> bool {
        self.seconds <= NOTED_S || self.seconds.is_multiple_of(NOTE_EVERY_S)
    }
}

/// `NV2080_CTRL_GPUMON_SAMPLE_TYPE_PERFMON_UTIL`.
pub const SAMPLE_TYPE: u8 = 2;
/// `NV2080_CTRL_PERF_GPUMON_SAMPLE_COUNT_PERFMON_UTIL`.
pub const SAMPLES: usize = 72;
/// One `NV2080_CTRL_PERF_GPUMON_PERFMON_UTIL_SAMPLE`: the 8-byte timestamp, then six engine
/// samples (fb, gr, nvenc, nvdec, nvjpg, nvofa) of 128 bytes: util (percent x 100), vgpuScale,
/// procId, subProcessID, subProcessName[100], pad, pOsPidInfo (u64).
pub const SAMPLE_BYTES: usize = 776;
pub const ENGINE_BYTES: usize = 128;
pub const HEADER_BYTES: usize = 16;
/// The control's parameter size (the RM method table's 55888).
pub const PARAMS_BYTES: usize = HEADER_BYTES + SAMPLES * SAMPLE_BYTES;
/// `NV2080_GPUMON_PID_INVALID`.
pub const PID_INVALID: u32 = u32::MAX;
/// Engine slots inside a sample.
pub const FB: usize = 0;
pub const GR_ENGINE: usize = 1;
pub const ENGINES: usize = 6;

/// The last `SAMPLES` seconds of GR utilization (percent), oldest overwritten first. Kept small
/// and without a timestamp per sample (the kernel object must not call memset or memcpy, and
/// this lives inside every GPU's facts): the slots are one second apart, so a slot's timestamp
/// is the newest one less its age in seconds. A second without a read (an ioctl held the node
/// lock) gets the slot it would have had (`push`), so a sample never changes its time.
/// utilization.memory (FB) stays 0: which idle counter counts FB busy is not known.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    gr: [u8; SAMPLES],
    newest_ns: u64,
    next: u8,
    count: u8,
}

impl Default for Ring {
    fn default() -> Self {
        Self::NEW
    }
}

/// Nanoseconds between two samples.
pub const SAMPLE_NS: u64 = 1_000_000_000;

impl Ring {
    pub const NEW: Self = Self {
        gr: [0; SAMPLES],
        newest_ns: 0,
        next: 0,
        count: 0,
    };

    /// One read at `time_ns` (monotonic): GR utilization in percent since the read before.
    ///
    /// It fills every second since the newest sample, to the nearest whole one: usually one, up
    /// to `MAX_GAP_NS` when reads were missed (`Reader` gives nothing after a longer pause, and
    /// the caller empties the ring), and the percentage is the average over all of them. The
    /// timestamps stay whole seconds from the first sample's, at most half a second from the
    /// read's.
    pub fn push(&mut self, time_ns: u64, gr_pct: u32) {
        let seconds = if self.count == 0 {
            self.newest_ns = time_ns;
            1
        } else {
            let seconds = (time_ns.saturating_sub(self.newest_ns) + SAMPLE_NS / 2) / SAMPLE_NS;
            self.newest_ns += seconds * SAMPLE_NS;
            seconds
        };
        for _ in 0..seconds.min(SAMPLES as u64) {
            let at = usize::from(self.next);
            if let Some(slot) = self.gr.get_mut(at) {
                *slot = core::hint::black_box(gr_pct.min(100) as u8);
            }
            self.next = ((at + 1) % SAMPLES) as u8;
            self.count = (usize::from(self.count) + 1).min(SAMPLES) as u8;
        }
    }

    pub fn len(&self) -> usize {
        usize::from(self.count)
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// The timestamp of `slot`: the newest less one second per sample since.
    pub fn stamp(&self, slot: usize) -> u64 {
        let newest = (usize::from(self.next) + SAMPLES - 1) % SAMPLES;
        let age = (newest + SAMPLES - slot % SAMPLES) % SAMPLES;
        self.newest_ns.saturating_sub(age as u64 * SAMPLE_NS)
    }

    /// GR utilization in percent at `slot`.
    pub fn gr(&self, slot: usize) -> u32 {
        self.gr.get(slot).copied().map_or(0, u32::from)
    }

    /// Forgets every sample (the source stopped).
    pub fn clear(&mut self) {
        for slot in self.gr.iter_mut() {
            *slot = core::hint::black_box(0);
        }
        self.newest_ns = 0;
        self.next = 0;
        self.count = 0;
    }
}

fn put_le(out: &mut [u8], at: usize, value: u64, bytes: usize) {
    for index in 0..bytes {
        if let Some(byte) = out.get_mut(at + index) {
            *byte = core::hint::black_box((value >> (8 * index)) as u8);
        }
    }
}

fn put32(out: &mut [u8], at: usize, value: u32) {
    put_le(out, at, u64::from(value), 4);
}

fn put64(out: &mut [u8], at: usize, value: u64) {
    put_le(out, at, value, 8);
}

/// The `0x20802096` answer from `ring` into `params` (zeroed first): type, bufSize, count,
/// tracker (the slot the next sample goes to), then the samples in their slots. Every sample's
/// engines other than GR are 0, and no process is named (procId and subProcessID
/// `PID_INVALID`: which one was active is not known). False when `params` is not the control's
/// size.
pub fn gpumon_samples(ring: &Ring, params: &mut [u8]) -> bool {
    if params.len() != PARAMS_BYTES {
        return false;
    }
    for byte in params.iter_mut() {
        *byte = core::hint::black_box(0);
    }
    params[0] = SAMPLE_TYPE;
    put32(params, 4, (SAMPLES * SAMPLE_BYTES) as u32);
    put32(params, 8, ring.len() as u32);
    put32(params, 12, u32::from(ring.next));
    for slot in 0..SAMPLES {
        let sample = HEADER_BYTES + slot * SAMPLE_BYTES;
        let filled = slot < ring.len();
        if filled {
            put64(params, sample, ring.stamp(slot));
        }
        for engine in 0..ENGINES {
            let at = sample + 8 + engine * ENGINE_BYTES;
            let util = match engine {
                GR_ENGINE if filled => ring.gr(slot) * 100,
                _ => 0,
            };
            put32(params, at, util);
            put32(params, at + 8, PID_INVALID);
            put32(params, at + 12, PID_INVALID);
        }
    }
    true
}

#[cfg(test)]
#[path = "gp100_util_tests.rs"]
mod tests;
