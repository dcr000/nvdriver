//! GP100 (Tesla P100): the GPU temperature as the host reads it, NVIDIA's thresholds for these
//! cards, and the host's thermal ceiling over the clock plan.
//!
//! The sensor is the one nvidia-smi's "GPU Current Temp" and hwmon show under this driver
//! (`rmapi_node::update_live_telemetry`, `publish_temperature_only`): BAR0 `0x20400`, decoded
//! by `hwmon_telemetry::sensor_celsius` (integer °C in bits 8:0, 1 to 125 C, PRI error words
//! and all-ones refused). NVIDIA's own driver reads the TSENSE word `0x20460` instead
//! (recorded host reads); both are read only.
//!
//! Thresholds: NVIDIA's 580 driver answers `nvidia-smi -q` on both P100s with GPU Shutdown
//! Temp 85 C and GPU Slowdown Temp 82 C (`SHUTDOWN_C`, `SLOWDOWN_C`; 0x20808546 answers the
//! same, `nvml_ctrl::thermal_event_temp_gp100`). Our cold start writes no thermal threshold
//! or enable, and whether the chip's own slowdown and shutdown are armed after it is not known
//! (report 54), so the host keeps a ceiling of its own.
//!
//! The ceiling (`Ceiling::reading`, once a second from the park loop, read only and without
//! the node lock, which a busy ioctl stream can hold for many seconds): `TRIP_READINGS`
//! readings in a row at or above the threshold (`threshold_c`: `SLOWDOWN_C`, or a lower test
//! value) lower the limit moves' ceiling to the floor rung (`gp100_app_clock::floor_rung`,
//! the highest rung at or below 797 MHz: 784 MHz on card 0a, 759 MHz on card 09; the idle
//! drop to rung 0 still goes); it is released once every reading for `RELEASE_MS` was at
//! least `RELEASE_BELOW_C` under the threshold. A reading that is not a temperature neither
//! trips nor releases. The move itself is the limit moves' own checked
//! move (`Rtos::follow_limit`), at the next hold tick that gets the node lock.

/// The thermal sensor word (BAR0).
pub const SENSOR: u32 = 0x0002_0400;
/// NVIDIA's GPU Slowdown Temp and GPU Shutdown Temp on these cards (°C).
pub const SLOWDOWN_C: u32 = 82;
pub const SHUTDOWN_C: u32 = 85;
/// The lowest threshold a test may set (`threshold_c`).
pub const THRESHOLD_MIN_C: u32 = 50;
/// Readings (about 1 s apart) in a row at or above the threshold before the ceiling engages:
/// one stray reading does not move the card, and 3 s is short next to how fast a P100 heats.
pub const TRIP_READINGS: u8 = 3;
/// The release: every reading this far under the threshold (°C) for `RELEASE_MS`.
pub const RELEASE_BELOW_C: u32 = 5;
pub const RELEASE_MS: u64 = 30_000;

/// The threshold in force from the module parameter (`gp100_thermal_c`): a value from
/// `THRESHOLD_MIN_C` to `SLOWDOWN_C` lowers it (for a test), anything else (0 included) is
/// `SLOWDOWN_C`. It can never be raised.
pub const fn threshold_c(parameter: u32) -> u32 {
    if parameter >= THRESHOLD_MIN_C && parameter <= SLOWDOWN_C {
        parameter
    } else {
        SLOWDOWN_C
    }
}

/// What one reading changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    None,
    /// The ceiling engaged at this temperature (°C).
    Engaged {
        celsius: u32,
    },
    /// The ceiling was released at this temperature, after `ms` engaged with a peak of
    /// `peak` °C.
    Released {
        celsius: u32,
        peak: u32,
        ms: u64,
    },
    /// A reading that is not a temperature (the first of a run of them).
    Lost,
}

/// The thermal ceiling of one GPU. Small, so the kernel writes it in one piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ceiling {
    threshold: u8,
    hot: u8,
    engaged: bool,
    lost: bool,
    peak: u8,
    /// When it engaged, and since when every reading was cool enough (`NEVER`: not).
    engaged_ms: u64,
    cool_ms: u64,
}

const NEVER: u64 = u64::MAX;

impl Ceiling {
    /// A ceiling with the threshold `threshold_c(parameter)`.
    pub const fn new(parameter: u32) -> Self {
        Self {
            threshold: threshold_c(parameter) as u8,
            hot: 0,
            engaged: false,
            lost: false,
            peak: 0,
            engaged_ms: NEVER,
            cool_ms: NEVER,
        }
    }

    pub const fn threshold(&self) -> u32 {
        self.threshold as u32
    }

    pub const fn engaged(&self) -> bool {
        self.engaged
    }

    /// The ceiling the limit moves use: `ceiling` (already lowered by the other rules), at
    /// most `floor` while engaged.
    pub fn apply(&self, ceiling: usize, floor: usize) -> usize {
        if self.engaged {
            ceiling.min(floor)
        } else {
            ceiling
        }
    }

    /// One reading at `now_ms` (None: not a temperature).
    pub fn reading(&mut self, celsius: Option<u32>, now_ms: u64) -> Decision {
        let Some(celsius) = celsius else {
            self.hot = 0;
            self.cool_ms = NEVER;
            if self.lost {
                return Decision::None;
            }
            self.lost = true;
            return Decision::Lost;
        };
        self.lost = false;
        let threshold = self.threshold();
        if !self.engaged {
            if celsius < threshold {
                self.hot = 0;
                return Decision::None;
            }
            self.hot = self.hot.saturating_add(1);
            if self.hot < TRIP_READINGS {
                return Decision::None;
            }
            self.engaged = true;
            self.engaged_ms = now_ms;
            self.cool_ms = NEVER;
            self.peak = celsius.min(255) as u8;
            return Decision::Engaged { celsius };
        }
        self.peak = self.peak.max(celsius.min(255) as u8);
        if celsius + RELEASE_BELOW_C > threshold {
            self.cool_ms = NEVER;
            return Decision::None;
        }
        if self.cool_ms == NEVER {
            self.cool_ms = now_ms;
        }
        if now_ms.saturating_sub(self.cool_ms) < RELEASE_MS {
            return Decision::None;
        }
        let decision = Decision::Released {
            celsius,
            peak: u32::from(self.peak),
            ms: now_ms.saturating_sub(self.engaged_ms),
        };
        self.engaged = false;
        self.hot = 0;
        self.cool_ms = NEVER;
        self.engaged_ms = NEVER;
        decision
    }
}

#[cfg(test)]
#[path = "gp100_thermal_tests.rs"]
mod tests;
