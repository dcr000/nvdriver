// SPDX-License-Identifier: MIT
//! What a change of the two voltages needs besides the comparison in [`voltage`]: a limit while
//! the PMU's firmware moves them, and a way back that does not need the firmware. Nothing calls
//! this yet.
//!
//! [`voltage::check`] stops the PMU when a setting differs, and leaves the settings alone. That is
//! right as long as nobody asked for another voltage. During a move the settings have to differ,
//! and after a failed one they may be anything up to the limit.
//!
//! [`check_in_use`](super::check_in_use) and [`stop`](super::stop) compare with the settings that
//! the session has, and leave them alone too. So a caller has two things to do that nothing here
//! does for it. After each finished move, and after a way back, the session gets the settings that
//! are in force then. And the voltages go back to those from before the start before `stop`,
//! because the next start takes what it finds for the card's own.
//!
//! Outside sources: Nouveau in Linux v6.8 (MIT), `nvkm/subdev/gpio/gf119.c` and
//! `nvkm/subdev/volt/gk104.c`, and the names of the line's bits in envytools, as
//! `gp100_voltage.rs` has them.
use super::{mask, note, pmu, read, settle, voltage, Error, Host};
use voltage::{Voltage, LINE_SETTING, REGISTERS, UNREADABLE};

/// The place of the second regulator's duty in [`Voltage`], and of the first GPIO line. The seven
/// lines are the bits of the code, the lowest one first.
const DUTY: usize = 3;
const LINES: usize = 4;

/// Bits of a GPIO line: envytools `PGPIO.GPIO`, Nouveau `gf119_gpio_drive` and `gf119_gpio_sense`.
const LINE_MODE: u32 = 3 << 6;
const LINE_OUT: u32 = 1 << 12;
const LINE_DRIVEN: u32 = 1 << 13;
const LINE_PIN: u32 = 1 << 14;
const LINE_INVERTED: u32 = 1 << 15;
/// Nouveau's `gf119_gpio_drive` sets bit 0 after it has changed a line.
const LINE_UPDATE: u32 = 0xd604;
/// Nouveau's `gk104_volt_set` sets it with each duty.
const DUTY_UPDATE: u32 = 1 << 31;

/// The highest voltages that a move may reach, as the regulators are set for them.
#[derive(Clone, Copy, Debug)]
pub struct Highest {
    pub duty: u32,
    /// A higher code is a lower voltage.
    pub code: u32,
}

/// The level of a line's pin, if it is a plain output.
fn level(line: u32) -> Option<bool> {
    (line & (LINE_DRIVEN | LINE_MODE) == LINE_DRIVEN)
        .then_some((line & LINE_OUT != 0) != (line & LINE_INVERTED != 0))
}

/// The voltage code of the seven lines.
fn code(settings: &Voltage) -> Option<u32> {
    let mut code = 0;
    for (bit, line) in settings.iter().skip(LINES).enumerate() {
        code |= u32::from(level(*line)?) << bit;
    }
    Some(code)
}

/// `Error::Voltage` when a rail is above `highest`, or when something besides the duty and the
/// levels differs from `kept`. A register that did not read is no change, as in
/// [`voltage::check`]. If nothing else is wrong, it is `Error::Unreadable`.
fn compare(now: &Voltage, kept: &Voltage, highest: Highest) -> Result<(), Error> {
    let unread = now.contains(&UNREADABLE);
    let mut pairs = now.iter().zip(kept).enumerate();
    let same = pairs.all(|(index, (now, kept))| match index {
        _ if *now == UNREADABLE => true,
        DUTY => *now <= highest.duty,
        LINES.. => (now ^ kept) & !LINE_OUT == 0,
        _ => now == kept,
    });
    if !same || !code(now).map_or(unread, |code| code >= highest.code) {
        Err(Error::Voltage)
    } else if unread {
        Err(Error::Unreadable)
    } else {
        Ok(())
    }
}

/// The comparison while the firmware changes the voltages. When a rail is above `highest`, or
/// another setting differs from `kept`, or a register does not read, the regulators go back to
/// `kept`, see [`put_back`].
///
/// The seven lines are read one after the other, so one reading can be a mix of two codes. Only a
/// second one counts.
///
/// A change is always `Error::Voltage`, also when the way back failed: the same firmware may run on
/// other cards. `note::VOLTAGE_BACK` says what became of the way back.
///
/// Behind the error is how the reset of the PMU went, as in [`voltage::compare`]. Unless that is
/// `Ok`, the firmware may still run.
#[inline(never)]
pub fn check<H: Host>(
    host: &mut H,
    kept: &Voltage,
    highest: Highest,
) -> Result<(), (Error, Result<(), Error>)> {
    let mut now = voltage::words(host);
    let mut result = compare(&now, kept, highest);
    if result.is_err() {
        now = voltage::words(host);
        result = compare(&now, kept, highest);
    }
    let Err(error) = result else {
        return Ok(());
    };
    let changed = error == Error::Voltage;
    let code = if changed {
        note::VOLTAGE_CHANGED
    } else {
        note::VOLTAGE_UNREADABLE
    };
    voltage::note_words(host, code, &now);
    let (back, stopped) = match put_back(host, kept) {
        Ok(()) => (error, Ok(())),
        Err(failed) => failed,
    };
    let errno = stopped.map_or_else(Error::errno, |()| 0);
    host.note(code, errno as u32);
    Err((if changed { error } else { back }, stopped))
}

/// Stops the PMU and sets both regulators as in `kept`. It is `Ok` when every setting reads back
/// and the pins of the lines follow, `Error::Voltage` when one does not, and `Error::Unreadable`
/// when a register does not read, or did not when `kept` was read. Behind the error is how the
/// reset of the PMU went. When that failed, no regulator was written, even if the firmware is off
/// by then. After any error a rail may still be too high, and this can be called again.
///
/// The clocks stay as they are: nothing is known that lowers them without the firmware. So `kept`
/// has to be enough for the highest clock that may run by now, and is not always what was read
/// before the start. It is what was read after the last finished move, and as soon as a rising
/// voltage was read back and the clocks are about to follow, that.
#[inline(never)]
pub fn put_back<H: Host>(host: &mut H, kept: &Voltage) -> Result<(), (Error, Result<(), Error>)> {
    // While the firmware runs, it may set the same lines, and a mix of two codes can be a higher
    // voltage than both.
    let stopped = pmu::stop_firmware(host);
    let result = stopped.and_then(|()| set(host, kept));
    let errno = result.map_or_else(Error::errno, |()| 0);
    host.note(note::VOLTAGE_BACK, errno as u32);
    result.map_err(|error| (error, stopped))
}

fn set<H: Host>(host: &mut H, kept: &Voltage) -> Result<(), Error> {
    // That is no setting to go back to.
    if kept.contains(&UNREADABLE) {
        return Err(Error::Unreadable);
    }
    let now = voltage::words(host);
    // The rail that has to come down goes first. A code that cannot be read may be too low.
    let lines_first = match (code(&now), code(kept)) {
        (Some(now), Some(kept)) => now < kept,
        _ => true,
    };
    // A failure at one rail does not keep the other one from going back.
    let result = if lines_first {
        let lines = set_lines(host, &now, kept);
        lines.and(set_duties(host, &now, kept))
    } else {
        let duties = set_duties(host, &now, kept);
        duties.and(set_lines(host, &now, kept))
    };
    let back = settle(host, |host| Ok(is_back(host, kept)));
    if back.is_ok() {
        return result;
    }
    Err(if voltage::words(host).contains(&UNREADABLE) {
        Error::Unreadable
    } else {
        Error::Voltage
    })
}

fn set_lines<H: Host>(host: &mut H, now: &Voltage, kept: &Voltage) -> Result<(), Error> {
    let mut result = Ok(());
    let mut changed = false;
    // The lines that make the code higher go first, so no code on the way is a higher voltage than
    // both the present and the wanted one. When one of them fails, that holds only without the
    // others: from code 63 to 64 it would leave 0, the highest voltage there is.
    for lowers in [true, false] {
        if result.is_err() {
            break;
        }
        for (index, (register, _)) in REGISTERS.iter().enumerate().skip(LINES) {
            let wanted = kept[index];
            if now[index] != wanted && lowers == (level(wanted) == Some(true)) {
                changed = true;
                result = result.and(set_bits(host, *register, LINE_SETTING, wanted));
            }
        }
    }
    if changed {
        result = result.and(set_bits(host, LINE_UPDATE, 1, 1));
    }
    result
}

/// [`mask`] with a second try: one bad answer must not leave a rail too high. Not `touch`, which
/// would write a bad answer back.
fn set_bits<H: Host>(host: &mut H, register: u32, bits: u32, value: u32) -> Result<(), Error> {
    mask(host, register, bits, value).or_else(|_| mask(host, register, bits, value))
}

/// As `gk104_volt_set`: the period, then the duty. No move changes a period. If something else made
/// it longer, the old duty may be a higher voltage than both settings between the two writes. It is
/// not known whether the new period counts before the duty's update bit.
fn set_duties<H: Host>(host: &mut H, now: &Voltage, kept: &Voltage) -> Result<(), Error> {
    let mut result = Ok(());
    for period in [0, 2] {
        let duty = period + 1;
        if now[period] != kept[period] || now[duty] != kept[duty] {
            let (first, second) = (REGISTERS[period].0, REGISTERS[duty].0);
            result = result.and(host.write32(first, kept[period]));
            result = result.and(host.write32(second, kept[duty] | DUTY_UPDATE));
        }
    }
    Ok(result?)
}

fn is_back<H: Host>(host: &mut H, kept: &Voltage) -> bool {
    let mut registers = REGISTERS.iter().zip(kept).enumerate();
    registers.all(|(index, ((register, compared), kept))| {
        let Ok(value) = read(host, *register) else {
            return false;
        };
        let pin = Some(value & LINE_PIN != 0);
        let follows = index < LINES || level(*kept).is_none() || level(*kept) == pin;
        value & compared == *kept && follows
    })
}

#[cfg(test)]
#[path = "voltage_move_tests.rs"]
mod tests;
