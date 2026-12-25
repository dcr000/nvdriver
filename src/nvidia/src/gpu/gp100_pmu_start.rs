//! The PMU firmware part of [`start`](super::start), for the image of driver 580.178.04.
//!
//! That driver's ACR only protects the region. The PMU's own firmware, which the ACR
//! authenticated and left ready in the PMU, then loads FECS and GPCCS out of the region when it is
//! asked to. This module starts it, takes its first message, and sends it exactly the requests of
//! [`REQUESTS`]: the region, FECS, GPCCS. It never sends another one, and it writes no clock,
//! voltage, power or fan register (stock divergence SD-250). The firmware could change the voltage
//! by itself, so the voltage registers are read before it starts and compared until the graphics
//! falcons run, and by [`check_in_use`](super::check_in_use) from then on; a change stops the PMU
//! at once.
use super::{
    bind_pmu, note, read, reset_pmu, start_falcon, store, windowed, Error, Host, Layout, Session,
    CPUCTL, MAILBOX0, PMU,
};
use crate::{
    gpu::{
        gp106_upload::Bus,
        pmu_events::Handler,
        pmu_fbq::{
            self, bootstrap_request, region_request, Transport, COMMAND_ELEMENT, FALCON_FECS,
            FALCON_GPCCS, MESSAGE_ELEMENT, MSGQ_HEAD, MSGQ_OFFSET, MSGQ_TAIL, REQUEST_OFFSET,
        },
        pmu_irq_service::{BIT_EXTERNAL_ERROR, BIT_HALT, BIT_MESSAGE, IRQSTAT},
        pmu_level::{clock_domain_13_khz, PRAMIN},
        pmu_ls_start::{dmem_bytes, Arguments, ARGUMENT_BYTES, DMA_INDEX_VIRTUAL},
        pmu_surface_size::GV100_SUPER_SURFACE_BYTES,
    },
    le::idx,
};
use nv_rs_abi::NvStatus;

/// The memory the PMU's firmware shares with the driver, as large as on GV100, and where the PMU
/// sees it.
pub(super) const SURFACE_BYTES: u64 = GV100_SUPER_SURFACE_BYTES.next_multiple_of(0x1000);
pub(super) const SURFACE_VA: u64 = 0x400_0000;
/// Where the surface holds its own address in video memory.
const SURFACE_ADDRESS: u64 = 0x1_0600;
/// The fields of a GPIO line that set its pin: special function, mode, output, output enable and
/// inverted output. Bit 14 is the level read back.
const LINE_SETTING: u32 = 0xb0df;
/// The duty of a PWM channel. Bit 31 is its update trigger, which clears by itself.
const PWM_DUTY: u32 = 0x7fff_ffff;
/// The settings of the board's two voltage regulators with the bits that are compared: period and
/// duty of the two PWM channels, then the GPIO lines 0, 1, 2, 6, 7, 10 and 27, which carry the
/// voltage code of the other regulator. Only ever read here.
pub(super) const VOLTAGE: [(u32, u32); 11] = [
    (0x2_0340, u32::MAX),
    (0x2_0344, PWM_DUTY),
    (0x2_0348, u32::MAX),
    (0x2_034c, PWM_DUTY),
    (0xd610, LINE_SETTING),
    (0xd614, LINE_SETTING),
    (0xd618, LINE_SETTING),
    (0xd628, LINE_SETTING),
    (0xd62c, LINE_SETTING),
    (0xd638, LINE_SETTING),
    (0xd67c, LINE_SETTING),
];
pub(super) type Voltage = [u32; VOLTAGE.len()];
const FUSE_C04: u32 = 0x2_1c04;
const BUS_FLUSH: u32 = 0x7_0000;
/// The transfer indices the PMU's firmware expects: video memory, virtual, three of system memory.
const TRANSFERS: [(u32, u32); 5] = [(0xe00, 4), (0xe04, 0), (0xe08, 4), (0xe0c, 5), (0xe10, 6)];
const ANSWER_NS: u64 = 2_000_000_000;

/// Everything this driver ever asks of the PMU's firmware, in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Request {
    /// The region the ACR protected: region 1, offset 0.
    Region,
    /// Load a graphics falcon out of the region, after its reset.
    Bootstrap(u32),
}
pub(super) const REQUESTS: [Request; 3] = [
    Request::Region,
    Request::Bootstrap(FALCON_FECS),
    Request::Bootstrap(FALCON_GPCCS),
];

/// What [`start`](super::start) needs to start the PMU's firmware.
pub struct PmuFirmware<'a> {
    /// The PMU's entry in the region image, see [`boot_vector`].
    pub boot_vector: u32,
    /// A fresh one. It is shut down after the last request.
    pub transport: &'a mut Transport,
}

/// Where the PMU's bootloader starts: `bl_imem_off` of the header that the region image has for
/// falcon 0. `None` when the image holds no PMU firmware.
pub fn boot_vector(image: &[u8]) -> Option<u32> {
    let word = |at: usize| crate::le::get::u32(image, at);
    for entry in (0..8).map(|index| index * 24) {
        match word(entry)? {
            u32::MAX => return None,
            // Behind the 192-byte signature and four words.
            0 => return word((word(entry + 4)? as usize).checked_add(192 + 16)?),
            _ => {}
        }
    }
    None
}

pub(super) fn voltage<H: Host>(host: &mut H, words: &mut Voltage) -> Result<(), Error> {
    for (word, &(register, compared)) in words.iter_mut().zip(&VOLTAGE) {
        *word = read(host, register)? & compared;
    }
    Ok(())
}

/// Stops the PMU when a voltage register no longer reads as in `before`, or does not read at all.
/// The registers themselves are left alone.
pub(super) fn check_voltage<H: Host>(host: &mut H, before: &Voltage) -> Result<(), Error> {
    let mut now = [u32::MAX; VOLTAGE.len()];
    if voltage(host, &mut now).is_ok() && now.iter().eq(before) {
        return Ok(());
    }
    let stopped = reset_pmu(host);
    for &word in &now {
        host.note(note::VOLTAGE_CHANGED, word);
    }
    let errno = stopped.map_or_else(Error::errno, |()| 0);
    host.note(note::VOLTAGE_CHANGED, errno as u32);
    Err(Error::Voltage)
}

/// An empty surface that names itself.
pub(super) fn write_surface<H: Host>(host: &mut H, surface: u64) -> Result<(), Error> {
    store(host, surface, (0..SURFACE_BYTES / 4).map(|_| 0))?;
    let halves = (0..2).map(|half| (surface >> (32 * half)) as u32);
    store(host, surface + SURFACE_ADDRESS, halves)
}

#[inline(never)]
fn fetch<H: Host>(host: &mut H, address: u64, output: &mut [u8]) -> Result<(), Error> {
    windowed(host, |host, window| {
        let mut at = address;
        for word in output.as_chunks_mut::<4>().0 {
            let register = PRAMIN + (at & 0xffff) as u32;
            window.set_base(&mut Bus(&mut *host), at & !0xffff)?;
            idx::put_u32(word, 0, host.read32(register)?);
            at += 4;
        }
        Ok(())
    })
}

/// The ACR leaves the PMU halted, in light-secure mode, and still bound to the instance block that
/// maps the surface.
#[inline(never)]
fn check_handover<H: Host>(host: &mut H, layout: Layout) -> Result<(), Error> {
    let mode = read(host, PMU + 0x240)?;
    let state = read(host, PMU + CPUCTL)?;
    host.note(note::PMU_SCTL, mode);
    host.note(note::PMU_CPUCTL, state);
    if mode & 3 != 1 || state & 0x10 == 0 {
        return Err(Error::PmuFirmware);
    }
    host.note(note::LOAD_STAGE, 6);
    let bound = host.read32(PMU + 0x480)?;
    let mut repaired = 0;
    if bound & 0x4fff_ffff != 1 << 30 | (layout.instance() >> 12) as u32 {
        bind_pmu(host, layout.instance())?;
        repaired |= 1;
    }
    let mut kept = true;
    for (offset, value) in TRANSFERS {
        kept &= host.read32(PMU + offset)? == value;
    }
    if !kept {
        for (offset, value) in TRANSFERS {
            host.write32(PMU + offset, value)?;
        }
        repaired |= 2;
    }
    host.note(note::PMU_BIND_REPAIRED, repaired);
    host.note(note::LOAD_STAGE, 7);
    Ok(())
}

/// The argument block at the end of the PMU's data memory, as `pmu_ls_start` writes GV100's.
#[inline(never)]
fn write_arguments<H: Host>(host: &mut H) -> Result<(), Error> {
    let khz = clock_domain_13_khz(host, false, false)?.unwrap_or(0);
    host.note(note::PMU_CLOCK, khz);
    if khz == 0 {
        return Err(Error::PmuFirmware);
    }
    let fuse = read(host, FUSE_C04)?;
    let memory = dmem_bytes(read(host, PMU + 0x108)?);
    let Some(offset) = memory.checked_sub(ARGUMENT_BYTES as u32) else {
        return Err(Error::Firmware);
    };
    let bytes = Arguments {
        cpu_frequency_hz: khz.wrapping_mul(1000),
        surface_address: SURFACE_VA,
        surface_params: DMA_INDEX_VIRTUAL << 29 | GV100_SUPER_SURFACE_BYTES as u32,
        flags: if fuse & 1 == 0 { 4 } else { 0 },
        word_cb0: 0,
    }
    .to_bytes();
    let words = bytes.as_chunks::<4>().0;
    // Above this boundary the port needs its protected mode.
    let protected = memory > host.read32(PMU + 0x268)? << 8;
    let mode = if protected { 1 << 28 } else { 0 };
    host.write32(PMU + 0x1c0, offset & 0xffff | 1 << 24 | mode)?;
    for word in words {
        host.write32(PMU + 0x1c4, idx::u32(word, 0))?;
        if protected {
            host.read32(PMU + 0x1c0)?;
        }
    }
    host.write32(PMU + 0x1c0, offset & 0xffff | 1 << 25)?;
    let (mut wrong, mut hidden) = (0, 0);
    for word in words {
        let value = host.read32(PMU + 0x1c4)?;
        wrong += u32::from(value != idx::u32(word, 0));
        hidden += u32::from(value == u32::MAX || value & 0xfff0_0000 == 0xbad0_0000);
    }
    // A light-secure PMU may hide its memory; a word that reads as something else is an error.
    let hidden = hidden == words.len() as u32;
    host.note(
        note::PMU_ARGUMENTS_WRONG,
        if hidden { u32::MAX } else { wrong },
    );
    if wrong != 0 && !hidden {
        return Err(Error::Fault);
    }
    host.note(note::LOAD_STAGE, 8);
    Ok(())
}

/// Two seconds with the firmware running, however soon its first message comes: long enough to see
/// a voltage that moves only once the firmware has settled.
#[inline(never)]
fn watch<H: Host>(host: &mut H, surface: u64, before: &Voltage) -> Result<(), Error> {
    let start = host.monotonic_ns();
    let (mut arrived, mut checks) = (false, 0);
    loop {
        check_voltage(host, before)?;
        checks += 1;
        let elapsed = host.monotonic_ns().wrapping_sub(start);
        if !arrived {
            let mut first = [0; 4];
            fetch(host, surface + u64::from(MSGQ_OFFSET), &mut first)?;
            arrived = host.read32(MSGQ_HEAD)? != host.read32(MSGQ_TAIL)? || first != [0; 4];
            if arrived {
                host.note(note::PMU_ANSWER_MS, (elapsed / 1_000_000) as u32);
            }
        }
        if elapsed >= ANSWER_NS {
            break;
        }
        host.delay_us(1000);
        host.tick();
    }
    host.note(note::VOLTAGE_CHECKS, checks);
    for register in [PMU + CPUCTL, PMU + MAILBOX0, PMU + 0x044, IRQSTAT] {
        let value = host.read32(register)?;
        host.note(note::PMU_RUNNING, value);
    }
    if !arrived {
        return Err(Error::Timeout);
    }
    if host.read32(PMU + CPUCTL)? & 0x10 != 0 {
        return Err(Error::PmuFirmware);
    }
    Ok(())
}

/// Starts the firmware the ACR left in the PMU and takes its first message.
#[inline(never)]
pub(super) fn start<H: Host>(
    host: &mut H,
    session: &mut Session,
    firmware: &mut PmuFirmware<'_>,
) -> Result<(), Error> {
    let layout = session.layout;
    let before = &session.voltage;
    check_voltage(host, before)?;
    check_handover(host, layout)?;
    write_arguments(host)?;
    host.note(note::PMU_BOOT_VECTOR, firmware.boot_vector);
    host.write32(PMU + 0x104, firmware.boot_vector)?;
    session.pmu_runs = true;
    start_falcon(host, PMU)?;
    host.note(note::LOAD_STAGE, 9);
    watch(host, layout.surface(), before)?;
    if host.read32(IRQSTAT)? & BIT_MESSAGE != 0 {
        host.write32(PMU + 0x004, BIT_MESSAGE)?;
    }
    firmware.transport.set_pascal_command_heads();
    let mut queues = Queues::new(host, layout.surface(), before);
    let received = firmware.transport.receive_init(&mut queues);
    let taken = queues.finish(note::PMU_FIRST_MESSAGE, received);
    if taken.is_err() {
        note_queue(host, firmware.transport);
    }
    taken?;
    let value = firmware.transport.falcon_value();
    host.note(note::PMU_FALCON_VALUE, u32::from(value) << 16);
    check_voltage(host, before)?;
    host.note(note::LOAD_STAGE, 10);
    Ok(())
}

/// Sends [`REQUESTS`]. The firmware runs on afterwards, without another request, until the teardown
/// resets the PMU.
#[inline(never)]
pub(super) fn request_graphics<H: Host>(
    host: &mut H,
    session: &Session,
    transport: &mut Transport,
) -> Result<(), Error> {
    let before = &session.voltage;
    let mut result = Ok(());
    for (stage, request) in (11..).zip(REQUESTS) {
        result = send(host, session.layout.surface(), before, transport, request);
        if result.is_err() {
            break;
        }
        host.note(note::LOAD_STAGE, stage);
    }
    note_queue(host, transport);
    transport.shut_down();
    result?;
    for register in [super::FECS + 0x240, super::GPCCS + 0x240] {
        let value = host.read32(register)?;
        host.note(note::GRAPHICS_SCTL, value);
    }
    Ok(())
}

/// What the queue has seen: messages with a number or checksum out of order, refused ones, and the
/// PMU's pending interrupts.
fn note_queue<H: Host>(host: &mut H, transport: &Transport) {
    host.note(note::PMU_MESSAGES, transport.irregular_messages);
    host.note(note::PMU_MESSAGES, transport.rejected_messages);
    let pending = host.read32(IRQSTAT).unwrap_or(u32::MAX);
    host.note(note::PMU_INTERRUPTS, pending);
}

#[inline(never)]
fn send<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    request: Request,
) -> Result<(), Error> {
    let (code, mut bytes) = match request {
        Request::Region => (note::REGION_REQUEST, region_request(1, 0)),
        Request::Bootstrap(falcon) => (note::BOOTSTRAP_REQUEST, bootstrap_request(falcon, true)),
    };
    let mut queues = Queues::new(host, surface, before);
    let answered = transport.execute(&mut queues, &mut bytes);
    queues.finish(code, answered)?;
    // A damaged or refused message was in the queue, whatever the request's own answer says.
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    check_voltage(host, before)
}

/// The queues of the surface. An event message is refused: none is expected.
struct Queues<'a, H> {
    host: &'a mut H,
    surface: u64,
    voltage: &'a Voltage,
    /// The first error of `host`, which an `NvStatus` cannot name.
    error: Option<Error>,
}

impl<'a, H: Host> Queues<'a, H> {
    fn new(host: &'a mut H, surface: u64, voltage: &'a Voltage) -> Self {
        Self {
            host,
            surface,
            voltage,
            error: None,
        }
    }

    fn keep<T>(&mut self, result: Result<T, Error>) -> Result<T, NvStatus> {
        result.map_err(|error| {
            self.error.get_or_insert(error);
            pmu_fbq::GENERIC
        })
    }

    fn at(&self, offset: u32, bytes: usize) -> Result<u64, NvStatus> {
        let fits = u64::from(offset) + bytes as u64 <= SURFACE_BYTES;
        if fits && offset.is_multiple_of(4) && bytes.is_multiple_of(4) {
            Ok(self.surface + u64::from(offset))
        } else {
            Err(NvStatus::INVALID_ARGUMENT)
        }
    }

    /// Notes how an exchange went: its status, with bit 16 for a failure on this side.
    fn finish(self, code: u32, result: Result<NvStatus, NvStatus>) -> Result<(), Error> {
        let value = match result {
            Ok(status) => status.0,
            Err(status) => 1 << 16 | status.0,
        };
        self.host.note(code, value);
        match (self.error, result) {
            (Some(error), _) => Err(error),
            (None, Ok(NvStatus::OK)) => Ok(()),
            (None, Ok(pmu_fbq::TIMEOUT)) => Err(Error::Timeout),
            (None, _) => Err(Error::PmuFirmware),
        }
    }
}

impl<H: Host> pmu_fbq::Io for Queues<'_, H> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.host.read32(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.host.write32(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, out.len())?;
        let result = fetch(self.host, address, out);
        self.keep(result)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, bytes.len())?;
        let words = bytes.as_chunks::<4>().0.iter();
        let result = store(self.host, address, words.map(|word| idx::u32(word, 0)));
        self.keep(result)
    }

    /// In place: an element is too large for the kernel's stack.
    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let used = header.len() + request.len();
        let Some(rest) = (COMMAND_ELEMENT as usize).checked_sub(used) else {
            return Err(NvStatus::INVALID_ARGUMENT);
        };
        self.surface_write(offset, header)?;
        self.surface_write(offset + REQUEST_OFFSET, request)?;
        let address = self.at(offset + used as u32, rest)?;
        let result = store(self.host, address, (0..rest / 4).map(|_| 0));
        self.keep(result)
    }

    /// The command must be in video memory before the queue head tells the PMU of it.
    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        let mut word = [0; 4];
        self.surface_read(0, &mut word)?;
        self.host.write32(BUS_FLUSH, 1)?;
        let result = super::wait(self.host, |host| {
            Ok(Some(host.read32(BUS_FLUSH)?).filter(|value| value & 3 == 0))
        });
        self.keep(result).map(|_| ())
    }

    fn timeout_start(&mut self) -> Result<u64, NvStatus> {
        Ok(self.host.monotonic_ns())
    }

    /// Every pass of a wait compares the voltage first.
    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        let checked = check_voltage(self.host, self.voltage);
        self.keep(checked)?;
        self.host.tick();
        let elapsed = self.host.monotonic_ns().wrapping_sub(*started);
        Ok(if elapsed >= ANSWER_NS {
            pmu_fbq::TIMEOUT
        } else {
            NvStatus::OK
        })
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        let pending = self.host.read32(IRQSTAT)?;
        if pending & BIT_HALT != 0 {
            return self.keep(Err(Error::PmuFirmware));
        }
        Ok(pending & (BIT_MESSAGE | BIT_EXTERNAL_ERROR) != 0)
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
        Ok(self.host.monotonic_ns() as u32)
    }

    fn event(
        &mut self,
        _handler: Option<&'static Handler>,
        message: &[u8; MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        let kind = u32::from(message[5]) << 8 | u32::from(message[6]);
        self.host.note(note::PMU_EVENT, kind);
        self.keep(Err(Error::PmuFirmware))
    }
}
