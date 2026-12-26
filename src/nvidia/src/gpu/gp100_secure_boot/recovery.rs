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
    note, pmu, read, step,
    voltage::{self, Voltage},
    Error, Host, Session, Stage, PMC_ENABLE_FIFO,
};
use crate::gpu::{
    gv11b_gr::FECS_MAILBOX1,
    legacy_hal::pre_gsp_boot::{push_fecs_method, FECS_METHOD_HALT_PIPELINE},
    pmu_fbq::{Transport, MSGQ_HEAD, MSGQ_TAIL},
    registers::RegisterIo,
};
use nv_rs_abi::NvStatus;

/// Bit 0 lets PFIFO in, bit 16 is the access to semaphores.
pub const PGRAPH_FIFO_ACCESS: u32 = 0x40_0500;
const FIFO_ACCESS_ENABLE: u32 = 0x1_0001;
/// How long all waits of one [`recover`] may take together. Its caller gives up after 10 s, and
/// holds the lock that keeps others off the PRAMIN window until then.
const RECOVERY_NS: u64 = 3_000_000_000;
/// How long FECS may take to halt the pipeline. In a hung engine it may never do so.
const HALT_NS: u64 = 100_000_000;

/// The steps of [`recover`]. The letters go on from those of its caller, which are a to c, and from
/// j.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RecoveryStep {
    /// The voltage is as before the start, PFIFO is kept out of PGRAPH, and FECS was asked to halt.
    FifoOut = b'd',
    /// GR went through its reset.
    Reset = b'e',
    /// PGRAPH is set up, with the same units.
    Setup = b'f',
    /// The PMU has loaded FECS and GPCCS.
    Loaded = b'g',
    /// Both run and want contexts of the same sizes, and PFIFO is let into PGRAPH again.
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
    match session.reset_mask & !PMC_ENABLE_FIFO {
        0 => Err(Error::Absent),
        bits => graphics::cycle(host, bits, 1000),
    }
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

/// Asks FECS to halt the pipeline, so that the reset does not cut off a context save. Nouveau's
/// `gf100_gr_reset` (Linux v6.8, MIT) does the same, and like it this goes on when FECS says that it
/// failed or says nothing: that it answers on a GP100 was not seen on a card. The voltage is watched
/// meanwhile.
fn halt_pipeline<H: Host>(host: &mut H, before: &Voltage) -> Result<(), Error> {
    let deadline = host.monotonic_ns().saturating_add(HALT_NS);
    let asked = host.write32(FECS_MAILBOX1, u32::MAX).is_ok()
        && push_fecs_method(host, FECS_METHOD_HALT_PIPELINE, u32::MAX).is_ok();
    if !asked {
        return Ok(());
    }
    // The end of the time is no error here, whatever the mailbox holds then. An `Error::Timeout`
    // comes from the PMU's reset, after a voltage that did not read, and ends the recovery.
    let said = voltage::wait(host, before, |host| {
        let value = host.read32(FECS_MAILBOX1)?;
        let done = matches!(value, 1 | 2) || host.monotonic_ns() >= deadline;
        Ok(done.then_some(value))
    })?;
    host.note(note::RECOVERY_HALT, said);
    Ok(())
}

/// The order of Nouveau's `gf100_gr_reset` (Linux v6.8, MIT): PFIFO out of PGRAPH, GR through reset,
/// PGRAPH's setup, both falcons out of the region again, both started. Then PFIFO is let in once
/// more.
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
            halt_pipeline(host, before)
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
            if start_falcons(host, before)? != sizes {
                return Err(Error::Fault);
            }
            // The start of both clears what the setup has written here (`gr_golden::gp100`), and no
            // golden context follows that writes it again. nvgpu enables the access again after its
            // reset too (`gk20a_fifo_handle_mmu_fault_locked` in `gk20a/fifo_gk20a.c`,
            // OE4T/linux-nvgpu, l4t/l4t-r32.7.4, MIT), and Nouveau's `gf100_gr_intr` writes both
            // bits. That a GP100 needs it here was not seen on a card. GR's runlist is still paused.
            host.write32(PGRAPH_FIFO_ACCESS, FIFO_ACCESS_ENABLE)?;
            if read(host, PGRAPH_FIFO_ACCESS)? & FIFO_ACCESS_ENABLE != FIFO_ACCESS_ENABLE {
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
