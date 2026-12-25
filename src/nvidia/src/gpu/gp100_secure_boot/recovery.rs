// SPDX-License-Identifier: MIT
//! The reset of GR after a program error that it does not get over by itself, and the second start
//! of FECS and GPCCS.
//!
//! The PMU's firmware still runs since [`start`](super::start), so it loads both falcons out of the
//! protected region again when it is asked to. The region, the PMU and the MMU's buffers stay as
//! they are.
use super::{
    firmware::request_graphics,
    graphics::{self, start_falcons, ContextSizes},
    mask, note, pmu, read, step, voltage, Error, Host, Session, Stage, PMC_ENABLE, PMC_ENABLE_FIFO,
};
use crate::gpu::{
    pmu_fbq::{Transport, MSGQ_HEAD, MSGQ_TAIL},
    registers::RegisterIo,
};
use nv_rs_abi::NvStatus;

/// Bit 0 lets PFIFO in.
pub const PGRAPH_FIFO_ACCESS: u32 = 0x40_0500;
/// How long all waits of one [`recover`] may take together. Its caller gives up after 10 s, and
/// holds the lock that keeps others off the PRAMIN window until then.
const RECOVERY_NS: u64 = 3_000_000_000;

/// The steps of [`recover`]. The letters go on from those of its caller, which are a to c, and from
/// j.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RecoveryStep {
    /// The voltage is as before the start, and PFIFO is kept out of PGRAPH.
    FifoOut = b'd',
    /// GR went through its reset.
    Reset = b'e',
    /// PGRAPH is set up, with the same units.
    Setup = b'f',
    /// The PMU has loaded FECS and GPCCS.
    Loaded = b'g',
    /// Both run and want contexts of the same sizes.
    Started = b'h',
    /// The voltage is still the same.
    Voltage = b'i',
    /// Only after a failure: the PMU is stopped, GR reset again.
    GivenUp = b'x',
}

/// A host whose waits end at `deadline`.
struct Limited<'a, H> {
    host: &'a mut H,
    deadline: u64,
}

impl<H: Host> RegisterIo for Limited<'_, H> {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        self.host.read32(register)
    }
    fn write32(&mut self, register: u32, value: u32) -> Result<(), NvStatus> {
        self.host.write32(register, value)
    }
}

impl<H: Host> Host for Limited<'_, H> {
    fn delay_us(&mut self, microseconds: u32) {
        self.host.delay_us(microseconds);
    }
    fn monotonic_ns(&mut self) -> u64 {
        self.host.monotonic_ns()
    }
    fn tick(&mut self) {
        self.host.tick();
    }
    fn note(&mut self, code: u32, value: u32) {
        self.host.note(code, value);
    }
    fn expired(&mut self) -> bool {
        self.host.monotonic_ns() >= self.deadline
    }
    fn recovery_step(&mut self, step: RecoveryStep, errno: i32, microseconds: u64) {
        self.host.recovery_step(step, errno, microseconds);
    }
}

/// GR off and on again, each compared. PFIFO and the copy engines keep their bits: their channels
/// run on.
fn cycle_graphics_only<H: Host>(host: &mut H, session: &Session) -> Result<(), Error> {
    let bits = session.reset_mask & !PMC_ENABLE_FIFO;
    if bits == 0 {
        return Err(Error::Absent);
    }
    graphics::reset(host, bits)?;
    host.delay_us(1000);
    mask(host, PMC_ENABLE, bits, bits)?;
    if read(host, PMC_ENABLE)? & bits != bits {
        return Err(Error::Fault);
    }
    host.delay_us(1000);
    Ok(())
}

/// Runs a step of [`recover`] and reports how it ended and how long it took.
fn timed<H: Host, T>(
    host: &mut H,
    name: RecoveryStep,
    run: impl FnOnce(&mut H) -> Result<T, Error>,
) -> Result<T, Error> {
    let started = host.monotonic_ns();
    let result = run(host);
    let errno = result.as_ref().err().map_or(0, |error| error.errno());
    let elapsed = host.monotonic_ns().wrapping_sub(started);
    host.recovery_step(name, errno, elapsed / 1_000);
    result
}

/// The order of Nouveau's `gf100_gr_reset`: PFIFO out of PGRAPH, GR through reset, PGRAPH's setup,
/// both falcons out of the region again, both started.
fn restart<H: Host>(
    host: &mut H,
    session: &Session,
    transport: &mut Transport,
    sizes: ContextSizes,
    init_graphics: impl FnOnce(&mut H) -> Result<(), Error>,
) -> Result<(), Error> {
    let ready = session.pmu_runs && transport.is_ready();
    let (true, Some(layout), Some(before)) = (ready, session.layout, &session.voltage) else {
        return Err(Error::PmuFirmware);
    };
    let mut host = Limited {
        deadline: host.monotonic_ns().saturating_add(RECOVERY_NS),
        host,
    };
    let host = &mut host;
    step(host, Stage::Reset, |host| {
        timed(host, RecoveryStep::FifoOut, |host| {
            voltage::check(host, before)?;
            // A hung PGRAPH may not even answer here; the reset helps that too.
            if let Ok(value) = read(host, PGRAPH_FIFO_ACCESS) {
                let _ = host.write32(PGRAPH_FIFO_ACCESS, value & !1);
            }
            Ok(())
        })?;
        timed(host, RecoveryStep::Reset, |host| {
            cycle_graphics_only(host, session)
        })
    })?;
    step(host, Stage::GraphicsInit, |host| {
        // The setup has its own limit, 0.2 s of polls.
        timed(host, RecoveryStep::Setup, |host| {
            init_graphics(&mut *host.host)
        })
    })?;
    step(host, Stage::Requests, |host| {
        timed(host, RecoveryStep::Loaded, |host| {
            request_graphics(host, layout.surface(), before, transport, true)
        })
    })?;
    step(host, Stage::Falcons, |host| {
        timed(host, RecoveryStep::Started, |host| {
            // Every context in video memory was made for the first sizes.
            if start_falcons(host)? != sizes {
                return Err(Error::Fault);
            }
            Ok(())
        })?;
        timed(host, RecoveryStep::Voltage, |host| {
            voltage::check(host, before)
        })
    })
}

/// Resets GR while the card is in use and starts FECS and GPCCS again. `transport` is the one of the
/// start and `sizes` its result; `init_graphics` is the same setup and must fail when it finds other
/// units. The caller has paused GR's runlist and made PFIFO drop the context that GR had: it is
/// lost. The contexts of all other channels are in video memory and stay good.
///
/// There is no second try. An error leaves GR reset with nothing running in it and the PMU stopped,
/// so that this returns an error from then on, and the caller does not start this card again
/// ([`Session::distrusted`], [`Session::unreadable`]). Copy engines run on, and
/// [`stop`](super::stop) releases the region as ever.
#[inline(never)]
pub fn recover<H: Host>(
    host: &mut H,
    session: &mut Session,
    transport: &mut Transport,
    sizes: ContextSizes,
    init_graphics: impl FnOnce(&mut H) -> Result<(), Error>,
) -> Result<(), Error> {
    let started = host.monotonic_ns();
    let queue = [MSGQ_HEAD, MSGQ_TAIL].map(|register| host.read32(register).unwrap_or(0xffff));
    host.note(note::RECOVERY_QUEUE, queue[0] << 16 | queue[1] & 0xffff);
    let result = restart(host, session, transport, sizes, init_graphics)
        .map_err(|error| give_up(host, session, transport, error));
    let errno = result.map_or_else(Error::errno, |()| 0);
    host.note(note::RECOVERY_RESULT, errno as u32);
    let elapsed = host.monotonic_ns().wrapping_sub(started);
    host.note(note::RECOVERY_MS, (elapsed / 1_000_000) as u32);
    result
}

/// Leaves GR reset and the PMU stopped. Returns `error`, or what the last look at the voltage gives,
/// which matters more: a change concerns every card, a card that does not answer is lost.
#[inline(never)]
fn give_up<H: Host>(
    host: &mut H,
    session: &mut Session,
    transport: &mut Transport,
    mut error: Error,
) -> Error {
    transport.shut_down();
    let _ = timed(host, RecoveryStep::GivenUp, |host| {
        let mut stopped = Ok(());
        // Without a running PMU the session is marked already.
        if session.pmu_runs {
            if let (Some(before), false) = (
                &session.voltage,
                matches!(error, Error::Voltage | Error::Unreadable),
            ) {
                error = voltage::check(host, before).err().unwrap_or(error);
            }
            // If it cannot be stopped, `stop` tries again and says so.
            stopped = pmu::stop_firmware(host);
            session.pmu_runs = stopped.is_err();
            session.mark(host, error);
        }
        stopped.and(cycle_graphics_only(host, session))
    });
    error
}

#[cfg(test)]
#[path = "recovery_tests.rs"]
mod tests;
