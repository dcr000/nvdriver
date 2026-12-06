//! GP100 (Tesla P100): the GPU temperature as the host reads it, for the clock plan's notes.
//!
//! The sensor is the one nvidia-smi's "GPU Current Temp" and hwmon show under this driver
//! (`rmapi_node::update_live_telemetry`, `publish_temperature_only`): BAR0 `0x20400`, decoded
//! by `hwmon_telemetry::sensor_celsius` (integer °C in bits 8:0, 1 to 125 C, PRI error words
//! and all-ones refused). NVIDIA's own driver reads the TSENSE word `0x20460` instead
//! (recorded host reads); both are read only.

/// The thermal sensor word (BAR0).
pub const SENSOR: u32 = 0x0002_0400;
