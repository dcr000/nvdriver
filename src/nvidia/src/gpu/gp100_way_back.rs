//! GP100 PMU RTOS: the voltage both regulators go back to when the guard trips or a cycle ends
//! (`gp100_guard::restore`).
//!
//! Only the PMU firmware lowers the clocks, and a trip stops it at once. So after a trip the GPC
//! clock stays where the last request put it, until the next load. Going back to the boot
//! voltages under a high clock would leave the card short of voltage; the way back is therefore
//! the setting that belongs to the highest GPC clock that may run by now:
//! - it starts as the boot setting (`WayBack::new`);
//! - before a clock request that needs the voltage first, both regulators are read back at that
//!   voltage; the setting becomes what was read, never lower than before (`clocks_next`). A
//!   clock is not asked for before that, so the setting is always known;
//! - once a move is complete (the clock counted, every request answered, both regulators read
//!   back) the setting is what was read (`arrived`);
//! - the boot setting comes back at the end only when the last clock is at most the first
//!   point's, which the card holds at the boot voltages at every unload (`at_end`).
//!
//! Only settings read from the card in this cycle are kept (`gp100_guard::Window::setting_at`:
//! inside the guard's window), so nothing here ever asks for a voltage the card did not have.

use super::{
    gp100_guard::{Setting, Window},
    gp100_ladder::FFR_LIMIT_KHZ,
    gp100_operating_point::Point,
};

/// How long a voltage asked for may take to be read back before the clock request that waits
/// for it is given up. NVIDIA's driver's regulators are there about 1 ms after its request.
pub const RAILS_MS: u32 = 250;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WayBack {
    setting: Setting,
    /// A GPC clock above the first point's may run.
    raised: bool,
}

impl WayBack {
    /// The start of a cycle, no clock request sent yet: the snapshot covers whatever runs.
    pub const fn new(boot: Setting) -> Self {
        Self {
            setting: boot,
            raised: false,
        }
    }

    /// What a trip now puts back.
    pub const fn setting(self) -> Setting {
        self.setting
    }

    /// Before the clock request of a move to `target` that sets the voltage first: the way back
    /// from then on, once `values` (read in `window.watched()` order) show both regulators at
    /// the target voltages; None until they do. The old clock may still run, so neither
    /// regulator's setting goes down here.
    pub fn clocks_next(self, window: &Window, values: &[u32], target: &Point) -> Option<Self> {
        let read = window.setting_at(values, target.rails.map(|rail| rail.target_uv))?;
        Some(Self {
            setting: self.setting.higher(read),
            raised: self.raised || target.clocks[0] > FFR_LIMIT_KHZ,
        })
    }

    /// A move to `target` is complete: the way back is what `values` show, None (keep the one
    /// before) when they are not the target voltages.
    pub fn arrived(window: &Window, values: &[u32], target: &Point) -> Option<Self> {
        let read = window.setting_at(values, target.rails.map(|rail| rail.target_uv))?;
        Some(Self {
            setting: read,
            raised: target.clocks[0] > FFR_LIMIT_KHZ,
        })
    }

    /// What the regulators must be at when the cycle ends.
    pub const fn at_end(self, boot: Setting) -> Setting {
        if self.raised {
            self.setting
        } else {
            boot
        }
    }
}

#[cfg(test)]
#[path = "gp100_way_back_tests.rs"]
mod tests;
