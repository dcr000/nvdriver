// SPDX-License-Identifier: MIT
//! The requests that describe a GP100 to its PMU's firmware, up to the card's own voltage curve.
//!
//! NVIDIA's signed firmware can only calculate the voltage curve of the card it runs on, or change
//! a voltage or a clock, after the driver has described the board to it: P-states, regulators,
//! rails, temperature sensors, clock domains and FLLs. Each subject is a group of records in the
//! surface, and one request makes the firmware read it. This sends the groups that the caller has
//! made, and takes back what the firmware then knows: the voltage of both rails, their limits, and
//! the curve.
//!
//! No request here asks for a voltage or a clock. The voltage registers are compared with those of
//! before the start in every wait, after every answer and between two pieces of a group, and a
//! change stops the PMU. The first answer that is not as expected ends the list and the start.
//!
//! [O] The requests, their order and their sizes are those of NVIDIA's 580 driver at the start of
//! two Tesla P100s (`gp100_replay` in #2277, which also has the numbers in [`LIST`]). NVIDIA sends
//! more:
//! - 5 to 9 (power sensors), 10, 11 (unit 0x0c), 12, 13 (unit 0x06), 14 (unit 0x04) and 15
//!   (performance counters). #2277 can leave them out as well, and a card answered the rest.
//! - 24 and 27 are two temperature requests. No public source says what is in them. They may set
//!   a thermal limit in the firmware. So nothing may raise a clock after this list before that is
//!   known.
//! - 39 copies out variables that nothing here reads.
//!
//! **This list, without 24, 27 and 39, was not tested on a card.**
use super::{
    firmware::{exchange, note_queue, Queues},
    memory::{fetch, store_image},
    note,
    voltage::{self, Voltage},
    Error, Host,
};
use crate::{
    gpu::{
        gv100_pmu_tables::GROUPS as PERF_GROUPS,
        pmu_clk_groups::{ClkGroup, UNIT_CLK},
        pmu_clk_vf_status::{
            build_clk_vf_point_get_status_rpc, CLK_VF_POINT_STATUS_OFFSET, RM_WINDOW_BYTES,
        },
        pmu_fbq::{FixedSurface, Transport},
        pmu_vfe::build_gv100_vfe_load_rpc,
        pmu_volt::{
            build_unit_boardobjgrp_rpc, build_volt_load_rpc, build_volt_rail_get_voltage_rpc,
            is_valid_pmu_live_volt_uv, parse_volt_rail_get_voltage_reply, CLASS_THERM_CHANNEL,
            CLASS_THERM_DEVICE, CLASS_VOLT_DEVICE, CLASS_VOLT_POLICY, CLASS_VOLT_RAIL,
            SS_OFF_THERM_CHANNEL_SET, SS_OFF_THERM_DEVICE_SET, SS_OFF_VOLT_DEVICE_SET,
            SS_OFF_VOLT_POLICY_SET, SS_OFF_VOLT_RAIL_SET, SS_SIZE_THERM_CHANNEL_SET,
            SS_SIZE_THERM_DEVICE_SET, SS_SIZE_VOLT_DEVICE_SET, SS_SIZE_VOLT_POLICY_SET,
            SS_SIZE_VOLT_RAIL_SET, UNIT_THERM, UNIT_VOLT,
        },
    },
    le::idx,
};

pub const UNIT_PERF: u8 = 0x13;
const UNIT_PMGR: u8 = 0x18;
/// LOGIC and SRAM.
pub const RAILS: usize = 2;

/// Three bytes for each of 32 GPIO lines.
pub const PIN_BYTES: usize = 32 * 3;
/// A mask of the slots in use, then 16 slots of 32 bytes.
pub const LIMIT_BYTES: usize = 4 + 16 * 32;
/// The curve's window. Header and points are laid out as in `pmu_clk_vf_status`.
pub const CURVE_BYTES: usize = RM_WINDOW_BYTES;
/// Where a request's parameters start.
const PARAMETERS: usize = 0x10;
/// The longest request, rounded up.
const REQUEST_BYTES: usize = 0x220;
pub const BUFFER_BYTES: usize = CURVE_BYTES + REQUEST_BYTES;
/// So much of a group goes to or from the surface between two comparisons of the voltage.
const PIECE: usize = 0x1000;
/// The part of the points' header that says which points there are: type, class, count and a mask
/// for 2048 of them.
const POINTS_HEADER: usize = 8 + 2048 / 8;

/// A group of records: unit and class of the request that makes the firmware read it, and its
/// window in the surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    pub unit: u8,
    pub class: u8,
    pub offset: u32,
    pub bytes: u32,
}

/// What the caller knows of this card from its VBIOS and fuses, in the firmware's layout.
pub trait Records {
    /// Writes the records of `group` into its window, which is all zeros before. It is called twice
    /// for each group and has to do the same both times: before the card is touched, so that a
    /// missing record ends the start there, and for the request.
    fn write(&self, group: Group, window: &mut [u8]) -> Result<(), Error>;
    /// What each GPIO line of the board is for. Without it the firmware of a card halted at
    /// `LoadVoltage` (#2277).
    fn pins(&self) -> &[u8; PIN_BYTES];
    /// The equations that give the limits of the two rails.
    fn limits(&self) -> &[u8; LIMIT_BYTES];
}

/// What [`start`](super::start) needs to send the list.
pub struct StartList<'a> {
    pub records: &'a dyn Records,
    /// After the start it begins with the window of the curve, [`CURVE_BYTES`] long.
    pub buffer: &'a mut [u8; BUFFER_BYTES],
    /// Set once every request was answered as expected. Until then the buffer holds no curve. After
    /// a start that failed it says nothing. A firmware that reports success and writes no curve
    /// leaves every voltage in the window at 0.
    pub answers: &'a mut Option<Answers>,
}

/// What a rail may have, in microvolts. The firmware calculates it for this card. [O] NVIDIA's list
/// has the equations that the VBIOS gives for the rail's reliability limit, its lowest voltage and
/// its over-voltage limit, in this order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RailLimits {
    /// Falls on a warm card [O].
    pub warm_uv: u32,
    pub lowest_uv: u32,
    /// The same at every temperature [O].
    pub highest_uv: u32,
}

/// LOGIC first, then SRAM.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Answers {
    pub voltage_uv: [u32; RAILS],
    pub limits: [RailLimits; RAILS],
}

#[derive(Clone, Copy, Debug)]
enum Step {
    /// The group, and the room its request needs in the PMU's memory.
    Records(Group, usize),
    Pins,
    LoadVoltage,
    ReadVoltage(u8),
    /// Unit, function, size and two parameters of any other request.
    Plain(u8, u8, usize, [u32; 2]),
    StartEquations,
    LimitEquations,
    Limits,
    Curve,
}

const fn perf(index: usize, room: usize) -> Step {
    let group = PERF_GROUPS[index];
    Step::Records(
        Group {
            unit: UNIT_PERF,
            class: group.class,
            offset: group.surface,
            bytes: group.region,
        },
        room,
    )
}

const fn board(unit: u8, class: u8, window: (u32, u32), room: usize) -> Step {
    let (offset, bytes) = window;
    Step::Records(
        Group {
            unit,
            class,
            offset,
            bytes,
        },
        room,
    )
}

const fn clocks(group: ClkGroup, room: usize) -> Step {
    let window = group.set_window();
    let window = (window.offset as u32, window.len as u32);
    board(UNIT_CLK, group as u8, window, room)
}

const VOLT_DEVICES: (u32, u32) = (SS_OFF_VOLT_DEVICE_SET, SS_SIZE_VOLT_DEVICE_SET);
const VOLT_RAILS: (u32, u32) = (SS_OFF_VOLT_RAIL_SET, SS_SIZE_VOLT_RAIL_SET);
const VOLT_POLICIES: (u32, u32) = (SS_OFF_VOLT_POLICY_SET, SS_SIZE_VOLT_POLICY_SET);
const SENSORS: (u32, u32) = (SS_OFF_THERM_DEVICE_SET, SS_SIZE_THERM_DEVICE_SET);
const CHANNELS: (u32, u32) = (SS_OFF_THERM_CHANNEL_SET, SS_SIZE_THERM_CHANNEL_SET);

/// The requests with their numbers in NVIDIA's list.
const LIST: [(u8, Step); 28] = [
    (1, perf(0, 1056)),
    (2, perf(1, 272)),
    (3, perf(2, 480)),
    (4, perf(3, 272)),
    (16, Step::Pins),
    (17, board(UNIT_VOLT, CLASS_VOLT_DEVICE, VOLT_DEVICES, 64)),
    (18, board(UNIT_VOLT, CLASS_VOLT_RAIL, VOLT_RAILS, 80)),
    (19, board(UNIT_VOLT, CLASS_VOLT_POLICY, VOLT_POLICIES, 32)),
    (20, Step::LoadVoltage),
    (21, Step::ReadVoltage(0)),
    (22, Step::ReadVoltage(1)),
    (23, Step::Plain(UNIT_THERM, 6, 0x1c, [0, 0])),
    (25, board(UNIT_THERM, CLASS_THERM_DEVICE, SENSORS, 32)),
    (26, board(UNIT_THERM, CLASS_THERM_CHANNEL, CHANNELS, 48)),
    (28, Step::Plain(UNIT_THERM, 10, 0x14, [1, 0])),
    (29, Step::Plain(UNIT_THERM, 4, 0x14, [1, 0])),
    (30, clocks(ClkGroup::Domain, 400)),
    (31, clocks(ClkGroup::Prog, 176)),
    (32, clocks(ClkGroup::Adc, 64)),
    (33, clocks(ClkGroup::Nafll, 64)),
    (34, clocks(ClkGroup::VfPoint, 272)),
    // CLK_LOAD in nvgpu's `gpmuifclk.h` (OE4T/linux-nvgpu, `l4t/l4t-r32.7.4`, MIT): the voltage
    // sensors, then the mean of the measured clocks.
    (35, Step::Plain(UNIT_CLK, 10, 0x20, [2, 0x18])),
    (36, Step::Plain(UNIT_CLK, 10, 0x20, [4, 4])),
    (37, clocks(ClkGroup::FreqController, 224)),
    (38, Step::StartEquations),
    (40, Step::LimitEquations),
    (41, Step::Limits),
    (42, Step::Curve),
];

/// A request without parameters.
fn blank(buffer: &mut [u8], unit: u8, function: u8, bytes: usize) -> &mut [u8] {
    let request = &mut buffer[..bytes];
    idx::zero(request);
    request[1] = unit;
    request[2] = function;
    request
}

/// The records of a group, at the start of `buffer`.
fn fill<'b>(
    records: &dyn Records,
    group: Group,
    buffer: &'b mut [u8],
) -> Result<&'b mut [u8], Error> {
    let window = &mut buffer[..group.bytes as usize];
    idx::zero(window);
    records.write(group, window)?;
    Ok(window)
}

/// Whether the caller has records for every group.
pub fn try_records(list: &mut StartList<'_>) -> Result<(), Error> {
    *list.answers = None;
    for (_, step) in &LIST {
        if let Step::Records(group, _) = step {
            fill(list.records, *group, list.buffer)?;
        }
    }
    Ok(())
}

struct Link<'a, H> {
    host: &'a mut H,
    surface: u64,
    before: &'a Voltage,
    transport: &'a mut Transport,
    number: u8,
    /// As [`Queues::equations_run`].
    equations_run: bool,
}

impl<H: Host> Link<'_, H> {
    fn store(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        let mut address = self.surface + u64::from(offset);
        for piece in bytes.chunks(PIECE) {
            store_image(self.host, address, piece)?;
            voltage::check(self.host, self.before)?;
            address += PIECE as u64;
        }
        Ok(())
    }

    fn fetch(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        let mut address = self.surface + u64::from(offset);
        for piece in bytes.chunks_mut(PIECE) {
            fetch(self.host, address, piece)?;
            voltage::check(self.host, self.before)?;
            address += PIECE as u64;
        }
        Ok(())
    }

    /// Sends a request and puts the answer in its place.
    fn call(&mut self, request: &mut [u8]) -> Result<(), Error> {
        self.call_about(request, 0, None)
    }

    /// The same for a request about a window, see [`exchange`]. A short answer has no status, and
    /// none of these requests asks for one, so it is refused.
    fn call_about(
        &mut self,
        request: &mut [u8],
        room: usize,
        fixed: Option<FixedSurface>,
    ) -> Result<(), Error> {
        let call = u32::from(request[1]) << 8 | u32::from(request[2]);
        let name = u32::from(self.number) << 16 | call;
        self.host.note(note::LIST_REQUEST, name);
        let mut queues = Queues::new(self.host, self.surface, self.before);
        queues.equations_run = self.equations_run;
        let code = note::LIST_STATUS;
        let copied = exchange(queues, self.transport, code, request, room, fixed)?;
        if copied.is_caller_full() {
            Ok(())
        } else {
            Err(Error::PmuFirmware)
        }
    }

    /// Notes a voltage of an answer. One that cannot be is an error.
    fn voltage(&mut self, uv: u32) -> Result<u32, Error> {
        self.host.note(note::LIST_VOLTAGE, uv);
        if is_valid_pmu_live_volt_uv(uv) {
            Ok(uv)
        } else {
            Err(Error::PmuFirmware)
        }
    }

    #[inline(never)]
    fn records(
        &mut self,
        records: &dyn Records,
        group: Group,
        room: usize,
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        self.store(group.offset, fill(records, group, buffer)?)?;
        let mut request = build_unit_boardobjgrp_rpc(group.unit, group.class, false);
        let fixed = FixedSurface::of_group_set(group.unit, group.class);
        self.call_about(&mut request, room, fixed)
    }

    #[inline(never)]
    fn read_voltage(&mut self, rail: u8) -> Result<u32, Error> {
        let mut request = build_volt_rail_get_voltage_rpc(rail);
        self.call(&mut request)?;
        self.voltage(parse_volt_rail_get_voltage_reply(&request))
    }

    #[inline(never)]
    fn limits(&mut self, slots: u32, buffer: &mut [u8]) -> Result<[RailLimits; RAILS], Error> {
        let request = blank(buffer, UNIT_PERF, 14, 0x54);
        idx::put_u32(request, 0x50, slots);
        self.call(request)?;
        let mut limits = [RailLimits::default(); RAILS];
        for (rail, words) in limits.iter_mut().zip([PARAMETERS, PARAMETERS + 12]) {
            rail.warm_uv = self.voltage(idx::u32(request, words))?;
            rail.lowest_uv = self.voltage(idx::u32(request, words + 4))?;
            rail.highest_uv = self.voltage(idx::u32(request, words + 8))?;
            if rail.lowest_uv > rail.warm_uv.min(rail.highest_uv) {
                return Err(Error::PmuFirmware);
            }
        }
        Ok(limits)
    }

    /// The firmware wants the points' header in the window that it fills in.
    #[inline(never)]
    fn curve(&mut self, window: &mut [u8]) -> Result<(), Error> {
        const OFFSET: u32 = CLK_VF_POINT_STATUS_OFFSET as u32;
        let points = ClkGroup::VfPoint.set_window().offset as u32;
        idx::zero(window);
        self.fetch(points, &mut window[..POINTS_HEADER])?;
        let header = idx::u64(window, 0);
        self.store(OFFSET, window)?;
        let mut request = build_clk_vf_point_get_status_rpc();
        let fixed = Some(FixedSurface::ClkVfPointStatus);
        self.call_about(&mut request, 272, fixed)?;
        self.fetch(OFFSET, window)?;
        if idx::u64(window, 0) != header {
            return Err(Error::PmuFirmware);
        }
        Ok(())
    }

    #[inline(never)]
    fn run(&mut self, list: &mut StartList<'_>) -> Result<(), Error> {
        let records = list.records;
        let (window, buffer) = list.buffer.split_at_mut(CURVE_BYTES);
        let mut answers = Answers::default();
        for (number, step) in &LIST {
            self.number = *number;
            match *step {
                Step::Records(group, room) => self.records(records, group, room, window)?,
                Step::Pins => {
                    let request = blank(buffer, UNIT_PMGR, 4, 0xd4);
                    request[PARAMETERS] = (PIN_BYTES / 3) as u8;
                    let lines = &mut request[PARAMETERS + 1..][..PIN_BYTES];
                    idx::copy(lines, records.pins());
                    self.call(request)?;
                }
                Step::LoadVoltage => self.call(&mut build_volt_load_rpc())?,
                Step::ReadVoltage(rail) => {
                    answers.voltage_uv[usize::from(rail)] = self.read_voltage(rail)?;
                }
                Step::Plain(unit, function, bytes, [first, second]) => {
                    let request = blank(buffer, unit, function, bytes);
                    idx::put_u32(request, PARAMETERS, first);
                    if second != 0 {
                        idx::put_u32(request, PARAMETERS + 4, second);
                    }
                    self.call(request)?;
                }
                Step::StartEquations => {
                    // The event may come before the answer.
                    self.equations_run = true;
                    self.call(&mut build_gv100_vfe_load_rpc(true))?;
                }
                Step::LimitEquations => {
                    let request = blank(buffer, UNIT_PERF, 13, PARAMETERS + LIMIT_BYTES);
                    idx::copy(&mut request[PARAMETERS..], records.limits());
                    self.call(request)?;
                }
                Step::Limits => {
                    answers.limits = self.limits(idx::u32(records.limits(), 0), buffer)?;
                }
                Step::Curve => self.curve(window)?,
            }
        }
        *list.answers = Some(answers);
        Ok(())
    }
}

/// Sends the list. The firmware runs on afterwards, and the voltage and the clocks stay. What it
/// sends by itself then stays in its queue, which holds 15 messages. With one event every 1 to 95
/// seconds that is full after 15 seconds to 24 minutes. What the firmware does then is not known.
#[inline(never)]
pub fn send<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    list: &mut StartList<'_>,
) -> Result<(), Error> {
    let mut link = Link {
        host,
        surface,
        before,
        transport,
        number: 0,
        equations_run: false,
    };
    let result = link.run(list);
    note_queue(link.host, link.transport);
    result
}

#[cfg(test)]
#[path = "start_list_tests.rs"]
mod tests;
