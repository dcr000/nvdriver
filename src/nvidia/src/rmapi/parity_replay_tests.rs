//! Compares the controls that NVIDIA's driver 580.178.04 answered on a Tesla P100 PCIe 16 GB with what this node
//! answers for the same card, offline.
//!
//! `NV_RS_STOCK_LOG` names one or more recordings, separated by ':'. A recording is the text of an ioctl recorder,
//! one line per ioctl:
//!
//! ```text
//! <time> <tid> alloc parent <hex> new <hex> class <hex> status <hex> took <s>
//! <time> <tid> ctrl obj <hex> cmd <hex> size <n> status <hex> took <s> in <hex bytes> out <hex bytes>
//! ```
//!
//! A newer recorder writes one file per process, which starts with a `proc` line, and adds
//!
//! ```text
//! <time> <tid> mark <question of the program>(<its arguments>)
//! <time> <tid> alloc <as above> psize <n> in <hex bytes> out <hex bytes>
//! <time> <tid> free root <hex> parent <hex> old <hex> status <hex> took <s>
//! <time> <tid> ctrl <as above> [ptr <offset> <hex bytes before> <hex bytes after, or '='>]...
//! ```
//!
//! A folder in `NV_RS_STOCK_LOG` stands for all `*.log` files below it. Such a file has the name of its folder, or of
//! the last mark.
//!
//! Other lines are skipped. The objects are made again from the `alloc` lines, with default parameters where the
//! recording does not hold theirs, and each control is sent with the recorded bytes. The bytes that a `ptr` names are
//! compared too: they stand behind the parameters. The result is a table with one line per command and one of these
//! letters (the worst one of its calls):
//!
//! * A: stock answers 0, this node an error. A real gap.
//! * B: both answer 0, and words differ that are not known to change on their own.
//! * C: this node answers 0, stock an error.
//! * E: both refuse, with another status or other bytes.
//! * N: not replayed: the object could not be made here, or the kernel crate answers the command.
//! * P: the bytes agree, but the command has a pointer and what it names was not recorded.
//! * L: only words differ that also differ between two stock calls with the same request ("live").
//! * U: the reply is the request in both. That shows nothing, because a buffer may hold an older reply.
//! * D: equal.
//!
//! Optional inputs, both read on the machine that has the card and never stored here:
//!
//! * `NV_RS_P100_PROM`: the bytes of the PROM window (BAR0 from 0x300000), or the VBIOS image.
//! * `NV_RS_P100_REGS`: lines `<offset hex> <value hex>` with BAR0 words. The report lists the words that were asked
//!   for and are not in it.
//! * `NV_RS_STOCK_ADMIN=1`: the recorded programs ran as root.
//! * `NV_RS_PARITY_DETAIL`: commands (hex, separated by ',') to show in full: all words that differ, the letters of
//!   each GPU (numbered as in the recording's list of GPUs), and stock's replies to the calls that this node refused.
//!
//! Bytes of a reply that may name one card (UUID, serial number, PDI, part numbers, VBIOS data) are never printed.
use super::channel::{self, PageDir};
use super::channel_tests::RecordingEngine;
use super::client::{self, UserWrites};
use super::escape;
use super::event;
use super::gpu::{self, GpuFacts, GrFloorsweeping};
use super::memory::VideoRegion;
use super::node::{self, Call, ControlNode, Step};
use super::nvml_ctrl;
use super::replay_tests::CaptureOs;
use super::server::{self, Caller};
use super::status;
use super::system::Gpu;
use super::vaspace;
use crate::gpu::pascal_sm_order::PesMasks;
use nv_rs_abi::{CardInfo, PciInfo};
extern crate std;
use std::{
    boxed::Box,
    cell::RefCell,
    collections::{BTreeMap, BTreeSet},
    format,
    string::{String, ToString},
    vec::Vec,
};

type Node = ControlNode<16, 1024>;

const GP100: u32 = 0x1300_00a1;
const P100_PCI: u32 = 0x15f8_10de;
const VRAM_BYTES: u64 = 16 << 30;
/// The answer of a register that cannot be read.
const UNREADABLE: u32 = 0xbadf_5040;
const PROM_BASE: u64 = 0x30_0000;
const PROM_END: u64 = 0x40_0000;

/// `FbGeometry::REGISTERS` as two cards read them (`fb_geometry_decodes_gp100_tesla_p100_as_hbm2`).
const FB_WORDS: [u32; 11] = [
    8,
    0x10,
    0,
    0,
    0,
    0x10,
    0x221b_0118,
    0x0002_0080,
    0x0002_0080,
    0xd0b,
    0xbadf_0000,
];

/// Controls that the kernel crate answers itself (`handle_pmu_mig_control` and the NVPCF call): this node is not asked.
const KERNEL_ANSWERS: [u32; 5] = [0x2080_2607, 0x2080_2608, 0x2080_2609, 0x2080_2620, 0x13b];
/// Controls after which the kernel crate does more than this node shows.
const KERNEL_ADDS: [u32; 6] = [
    0x2080_1702,
    0x2080_e61e,
    0x2080_e0af,
    0xa06c_0107,
    0xa06f_0109,
    0xa06c_0103,
];
/// Commands with a pointer in their parameters (`ControlNode::nested_plan`, the three strings of 0x101 and the name
/// of 0x202).
const POINTER_COMMANDS: [u32; 21] = [
    0x101,
    0x202,
    0x80_0201,
    0x80_1102,
    0x80_1104,
    0x80_1301,
    0x80_1401,
    0x80_1701,
    0x80_170d,
    0x80_1b01,
    0x80_1c01,
    0x2080_0101,
    0x2080_0123,
    0x2080_0124,
    0x2080_0802,
    0x2080_1301,
    0x2080_1802,
    0xa0bc_0101,
    gpu::CMD_GR_INFO,
    super::memory::CMD_MEM_SURFACE_INFO,
    channel::CMD_CHANNEL_LIST,
];
/// Commands whose reply may name one card.
const PRIVATE_COMMANDS: [u32; 10] = [
    0x274,
    0x275,
    0x2080_013f,
    0x2080_014a,
    0x2080_014b,
    0x2080_0156,
    0x2080_0169,
    0x2080_0803,
    0x2080_0806,
    0x2080_880a,
];

/// The two lists of GPU properties, and their entries that hold the two halves of the PDI.
const GPU_INFO_LISTS: [u32; 2] = [0x2080_0101, 0x2080_0102];
const PDI_ENTRIES: [u32; 2] = [0x23, 0x24];

fn word(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}
fn quad(bytes: &[u8], offset: usize) -> u64 {
    u64::from(word(bytes, offset)) | u64::from(word(bytes, offset + 4)) << 32
}
/// Copies as much as both have.
fn overlay(to: &mut [u8], from: &[u8]) {
    let len = to.len().min(from.len());
    to[..len].copy_from_slice(&from[..len]);
}
fn put(bytes: &mut [u8], offset: usize, value: u32) {
    bytes[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}
/// The bytes as words, the last one filled up with zeros.
fn words(bytes: &[u8]) -> Vec<u32> {
    bytes
        .chunks(4)
        .map(|chunk| {
            let mut four = [0u8; 4];
            four[..chunk.len()].copy_from_slice(chunk);
            u32::from_le_bytes(four)
        })
        .collect()
}
fn hex_word(text: &str) -> Option<u32> {
    u32::from_str_radix(text.trim_start_matches("0x"), 16).ok()
}
fn hex_bytes(text: &str) -> Option<Vec<u8>> {
    if text == "-" {
        return Some(Vec::new());
    }
    if !text.is_ascii() || !text.len().is_multiple_of(2) {
        return None;
    }
    (0..text.len() / 2)
        .map(|index| u8::from_str_radix(&text[2 * index..2 * index + 2], 16).ok())
        .collect()
}

// ---- The recording ----

#[derive(Clone, Debug, PartialEq, Eq)]
enum Event {
    Alloc {
        parent: u32,
        handle: u32,
        class: u32,
        status: u32,
        params: Option<AllocParams>,
    },
    Control {
        object: u32,
        cmd: u32,
        status: u32,
        size: usize,
        /// The parameters before and after, up to the limit of the recorder (60000 bytes).
        input: Vec<u8>,
        output: Vec<u8>,
        pointers: Vec<Pointer>,
    },
    Free {
        client: u32,
        handle: u32,
    },
    /// What the program does from here on.
    Mark(String),
}

impl Event {
    /// The handle that the event names: a client or an object.
    fn named(&self) -> Option<u32> {
        match self {
            Self::Alloc { parent, .. } => Some(*parent),
            Self::Control { object, .. } => Some(*object),
            Self::Free { client, .. } => Some(*client),
            Self::Mark(_) => None,
        }
    }
}

/// The parameters of an allocation. `size` is what the caller said, 0 for nothing.
#[derive(Clone, Debug, PartialEq, Eq)]
struct AllocParams {
    size: usize,
    bytes: Vec<u8>,
}

/// What the pointer at `at` in the parameters of a control names. The recorder does not know the length, so there may
/// be more bytes than the command uses.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Pointer {
    at: usize,
    before: Vec<u8>,
    after: Vec<u8>,
}

/// One recorded process.
#[derive(Debug, Default, PartialEq, Eq)]
struct Process {
    events: Vec<Event>,
}

/// One recorded program.
#[derive(Default)]
struct Recording {
    name: String,
    /// The program made a compute object: it is a CUDA program and not only NVML.
    cuda: bool,
    /// The events with their thread.
    events: Vec<(u32, Event)>,
    /// `alloc` and `ctrl` lines that could not be read.
    unreadable: usize,
    /// From the newer recorder: one process, and the pointers are recorded.
    whole: bool,
}

/// `None`: another kind of line. `Some(None)`: a line that should be readable and is not.
fn parse_line(line: &str) -> Option<Option<(u32, Event)>> {
    let tokens: Vec<&str> = line.split_whitespace().collect();
    let kind = *tokens.get(2)?;
    let thread = tokens[1].parse().ok();
    let place = |key: &str| tokens.iter().skip(3).position(|token| *token == key);
    let value = |key: &str| place(key).and_then(|at| tokens.get(at + 4).copied());
    let number = |key: &str| value(key).and_then(hex_word);
    let event = match kind {
        "alloc" => (|| {
            Some(Event::Alloc {
                parent: number("parent")?,
                handle: number("new")?,
                class: number("class")?,
                status: number("status")?,
                params: match value("psize") {
                    Some(size) => Some(AllocParams {
                        size: size.parse().ok()?,
                        bytes: hex_bytes(value("in")?)?,
                    }),
                    None => None,
                },
            })
        })(),
        "free" if number("status") != Some(0) => return None,
        "free" => number("root")
            .zip(number("old"))
            .map(|(client, handle)| Event::Free { client, handle }),
        "mark" => tokens
            .get(3)
            .and_then(|text| text.split('(').next())
            .map(|text| Event::Mark(text.to_string())),
        "ctrl" => (|| {
            let size: usize = value("size")?.parse().ok()?;
            // Without parameters nothing stands behind `in` and `out`.
            let bytes = |key: &str| {
                place(key)?;
                hex_bytes(value(key).filter(|text| *text != "out").unwrap_or(""))
            };
            let (input, output) = (bytes("in")?, bytes("out")?);
            if input.len() > size || output.len() != input.len() {
                return None;
            }
            let mut pointers = Vec::new();
            for at in (3..tokens.len()).filter(|at| tokens[*at] == "ptr") {
                let before = hex_bytes(tokens.get(at + 2)?)?;
                let after = match *tokens.get(at + 3)? {
                    "=" => before.clone(),
                    text => hex_bytes(text)?,
                };
                let at = hex_word(tokens[at + 1])? as usize;
                if at + 8 > input.len() || after.len() != before.len() {
                    return None;
                }
                pointers.push(Pointer { at, before, after });
            }
            Some(Event::Control {
                object: number("obj")?,
                cmd: number("cmd")?,
                status: number("status")?,
                size,
                input,
                output,
                pointers,
            })
        })(),
        _ => return None,
    };
    Some(thread.zip(event))
}

fn parse(name: &str, text: &str) -> Recording {
    let mut recording = Recording {
        name: name.to_string(),
        ..Recording::default()
    };
    for line in text.lines() {
        recording.whole |= line.split_whitespace().nth(2) == Some("proc");
        match parse_line(line) {
            Some(Some((thread, event))) => {
                const COMPUTE: u32 = channel::CLASS_COMPUTE_PASCAL_A;
                recording.cuda |= matches!(event, Event::Alloc { class: COMPUTE, .. });
                recording.events.push((thread, event));
            }
            Some(None) => recording.unreadable += 1,
            None => {}
        }
    }
    recording
}

/// A thread or a client of a recording.
type Party = (bool, u32);

/// The party that stands for all parties of the same process.
fn leader(leaders: &BTreeMap<Party, Party>, mut party: Party) -> Party {
    while let Some(&next) = leaders.get(&party).filter(|next| **next != party) {
        party = next;
    }
    party
}

/// The processes of a recording. The handles of objects repeat in each process, but those of clients do not: threads
/// that use the same client are of one process. A thread that names no client is of the process that last gave the
/// handle of the object it uses.
fn split(events: Vec<(u32, Event)>) -> Vec<Process> {
    const THREAD: bool = false;
    const CLIENT: bool = true;
    let mut clients = BTreeSet::new();
    let mut leaders: BTreeMap<Party, Party> = BTreeMap::new();
    let mut join = |thread: u32, other: Party| {
        let (a, b) = (leader(&leaders, (THREAD, thread)), leader(&leaders, other));
        leaders.insert(a, b);
    };
    let mut with_client = BTreeSet::new();
    for (thread, event) in &events {
        let named = match event {
            Event::Alloc {
                handle,
                class,
                status: 0,
                ..
            } if escape::is_client_class(*class) => {
                clients.insert(*handle);
                Some(*handle)
            }
            _ => event.named(),
        };
        if let Some(named) = named.filter(|named| clients.contains(named)) {
            with_client.insert(*thread);
            join(*thread, (CLIENT, named));
        }
    }
    let mut givers = BTreeMap::new();
    for (thread, event) in &events {
        let giver = event.named().and_then(|named| givers.get(&named));
        if let Some(giver) = giver.filter(|_| !with_client.contains(thread)) {
            join(*thread, (THREAD, *giver));
            with_client.insert(*thread);
        }
        if let Event::Alloc {
            handle, status: 0, ..
        } = event
        {
            givers.insert(*handle, *thread);
        }
    }
    let mut order = Vec::new();
    let mut processes: Vec<Process> = Vec::new();
    for (thread, event) in events {
        let who = leader(&leaders, (THREAD, thread));
        let at = order.iter().position(|known| *known == who);
        let at = at.unwrap_or_else(|| {
            order.push(who);
            processes.push(Process::default());
            order.len() - 1
        });
        processes[at].events.push(event);
    }
    processes
}

/// The GPU ids of the recorded machine, in the order stock lists them.
fn gpu_ids(events: &[Event]) -> Vec<u32> {
    let reply = |wanted: u32, most: usize| {
        events.iter().find_map(|event| match event {
            Event::Control {
                cmd,
                status: 0,
                output,
                ..
            } if *cmd == wanted => {
                let ids: Vec<u32> = words(output)
                    .into_iter()
                    .take(most)
                    .take_while(|id| *id != client::INVALID_ID && *id != 0)
                    .collect();
                (!ids.is_empty()).then_some(ids)
            }
            _ => None,
        })
    };
    reply(client::CMD_PROBED_IDS, 8)
        .or_else(|| reply(client::CMD_ATTACHED_IDS, 8))
        .or_else(|| reply(gpu::CMD_GPU_GET_ID, 1))
        .unwrap_or_default()
}

/// Which GPU the device allocated by event `at` belongs to. Its number is a parameter, which the recording does not
/// hold, so it is taken from the id that a subdevice of it reports, or else from the last question for an id.
fn gpu_of_device(events: &[Event], at: usize, ids: &[u32]) -> Option<usize> {
    let Event::Alloc {
        handle: device,
        ref params,
        ..
    } = events[at]
    else {
        return None;
    };
    if let Some(params) = params.as_ref().filter(|params| params.bytes.len() >= 4) {
        return Some(word(&params.bytes, 0) as usize).filter(|number| *number < ids.len());
    }
    let mut subdevices = Vec::new();
    for event in &events[at + 1..] {
        match event {
            Event::Alloc { handle, .. } if *handle == device => break,
            Event::Alloc {
                parent,
                handle,
                class: gpu::CLASS_SUBDEVICE,
                status: 0,
                ..
            } if *parent == device => subdevices.push(*handle),
            Event::Control {
                object,
                cmd: gpu::CMD_GPU_GET_ID,
                status: 0,
                output,
                ..
            } if subdevices.contains(object) && output.len() >= 4 => {
                return ids.iter().position(|id| *id == word(output, 0));
            }
            _ => {}
        }
    }
    events[..at].iter().rev().find_map(|event| match event {
        Event::Control {
            cmd: client::CMD_ID_INFO | client::CMD_ID_INFO_V2,
            input,
            ..
        } if input.len() >= 4 => ids.iter().position(|id| *id == word(input, 0)),
        _ => None,
    })
}

/// The engine of the channel group allocated by event `at`: its number is a parameter too, but the program binds the
/// group or one of its channels to the same engine.
fn engine_of_group(events: &[Event], at: usize) -> Option<usize> {
    const BIND_GROUP: u32 = 0xa06c_0102;
    const BIND_CHANNEL: u32 = 0xa06f_0104;
    let Event::Alloc { handle: group, .. } = events[at] else {
        return None;
    };
    let mut channels = Vec::new();
    for event in &events[at + 1..] {
        match event {
            Event::Alloc { handle, .. } if *handle == group => break,
            Event::Alloc { parent, handle, .. } if *parent == group => channels.push(*handle),
            Event::Control {
                object, cmd, input, ..
            } if (*cmd == BIND_GROUP && *object == group)
                || (*cmd == BIND_CHANNEL && channels.contains(object)) =>
            {
                return input.get(..4).map(|engine| word(engine, 0) as usize);
            }
            _ => {}
        }
    }
    None
}

// ---- The card ----

/// What was read from the real card.
#[derive(Default)]
struct Board {
    regs: BTreeMap<u32, u32>,
    prom: Vec<u8>,
    /// Registers that were asked for and are not in `regs`.
    missing: RefCell<BTreeSet<u32>>,
}

impl Board {
    fn from_environment() -> Self {
        let mut board = Self::default();
        if let Ok(path) = std::env::var("NV_RS_P100_PROM") {
            board.prom = std::fs::read(path).unwrap();
        }
        if let Ok(path) = std::env::var("NV_RS_P100_REGS") {
            for line in std::fs::read_to_string(path).unwrap().lines() {
                let mut parts = line.split_whitespace();
                if let (Some(offset), Some(value)) = (
                    parts.next().and_then(hex_word),
                    parts.next().and_then(hex_word),
                ) {
                    board.regs.insert(offset, value);
                }
            }
        }
        board
    }
    fn read(&self, offset: u64) -> Option<u32> {
        if (PROM_BASE..PROM_END).contains(&offset) {
            if self.prom.is_empty() {
                return None;
            }
            let at = (offset - PROM_BASE) as usize;
            // Behind the end of a shorter image the bus gives all ones.
            return Some(self.prom.get(at..at + 4).map_or(u32::MAX, |b| word(b, 0)));
        }
        let offset = u32::try_from(offset).ok()?;
        let value = self.regs.get(&offset).copied();
        if value.is_none() {
            self.missing.borrow_mut().insert(offset);
        }
        value
    }
}

/// What the runtime publishes on a card without a register or VBIOS read, with the values that the tests of this
/// directory hold for a P100.
fn known_facts(facts: &mut GpuFacts) {
    facts.pci_class = 0x03_0200;
    // The masks of `p100_pes` and `p100_fs` in `gpu_tests`: stock's unit order on that card follows from them.
    facts.gr_fs = facts.gr_fs.or(Some(GrFloorsweeping {
        gpc_mask: 0x3f,
        tpc_masks: [0x1f, 0x0f, 0x0f, 0x1f, 0x1f, 0x1f, 0, 0],
    }));
    facts.gpc_mask = facts.gpc_mask.or(Some(0x3f));
    let (five, four) = ([0x15, 0x0a, 0], [0x05, 0x0a, 0]);
    facts.gr_pes = Some(PesMasks {
        gpcs: 6,
        ppc_nr: 2,
        masks: [five, four, four, five, five, five],
    });
    let (_, _, last) = crate::mmu::vram::legacy_vram_window(
        crate::gpu::legacy_hal::chip::ChipId::Gp100,
        VRAM_BYTES,
    );
    facts.video = Some(VideoRegion { base: 0, last });
    facts.vram_total_bytes = VRAM_BYTES;
}

/// The aggregate ECC counts of the InfoROM, as `populate_live_inforom` of the kernel crate reads them from a flash
/// file system.
fn read_ecc_table(try_rd: impl Fn(u64) -> Option<u32>) -> Option<[[u32; 8]; 16]> {
    let mut object = std::vec![0u8; 4096];
    let mut table = [[0u32; 8]; 16];
    let len = crate::gpu::gp100_inforom::read_object_into(try_rd, b"ECC", &mut object)?;
    crate::gpu::vbios_devinit::parse_inforom_ecc_v41_into_with_checksum(
        &object[..len],
        false,
        &mut table,
    )
    .then_some(table)
}

/// The reads of `activate_legacy_runtime`, `read_vbios_facts` and `update_live_telemetry` of the kernel crate for a
/// GP100. They are repeated here because those functions need a PCI handle, which this crate does not have.
fn read_facts(facts: &mut GpuFacts, board: &Board) {
    let try_rd = |offset: u64| board.read(offset);
    let rd = |offset: u64| board.read(offset).unwrap_or(0);
    let bad = |value: u32| value >> 20 == 0xbad || value == u32::MAX;
    if !board.prom.is_empty() {
        if let Some((version, oem)) = nvml_ctrl::read_prom_bios_version(rd) {
            facts.bios_version = version;
            facts.bios_oem_version = oem;
        }
        facts.bios_version_read = true;
        facts.vbios_clocks = nvml_ctrl::read_prom_vbios_clocks(rd);
        facts.perf_test_spec = nvml_ctrl::read_prom_perf_test_spec(rd);
        facts.vbios_ecc_capable = nvml_ctrl::read_prom_vbios_ecc_capable(rd);
        facts.vbios_volt_pwm = nvml_ctrl::read_prom_vbios_volt_pwm_v50(rd);
        facts.vbios_volt3x_built = nvml_ctrl::read_prom_vbios_volt3x_built(rd);
        facts.vbios_fan_cooler_built = nvml_ctrl::try_read_prom_vbios_fan_cooler_built(try_rd);
        facts.vbios_ina3221 = nvml_ctrl::read_prom_vbios_ina3221(rd);
        facts.vbios_chip_sku = nvml_ctrl::read_prom_chip_sku(rd).unwrap_or([0; 4]);
        facts.vbios_boost_caps = nvml_ctrl::read_prom_boost_caps([0x130, 0], try_rd);
        if facts.vbios_volt3x_built == Some(false) {
            facts.volt_legacy_block = nvml_ctrl::read_prom_volt_legacy_block(try_rd, try_rd);
        }
        let policy = nvml_ctrl::read_prom_vbios_pwr_policy(rd);
        facts.vbios_pwr_limits_not_tgp = policy.is_some_and(|policy| !policy.tgp);
        match policy {
            Some(policy) => facts.set_vbios_pwr_limits(policy.limits),
            None => {
                facts.vbios_no_pwr_limit =
                    nvml_ctrl::try_read_prom_vbios_no_pwr_limit(try_rd) == Some(true)
            }
        }
        let inforom = Box::leak(Box::new(crate::gpu::gp100_inforom::Gp100InfoRom::EMPTY));
        if crate::gpu::gp100_inforom::read_into(try_rd, inforom) {
            facts.gp100_inforom = Some(inforom);
            facts.ecc_modes = Some(nvml_ctrl::read_ecc_modes(facts.flash_inforom(), try_rd));
        }
        facts.props.inforom_ecc_v41 = read_ecc_table(try_rd).map(|table| {
            let table: &'static [[u32; 8]; 16] = Box::leak(Box::new(table));
            nvml_ctrl::VbiosTableRef::Static(table)
        });
    }
    if let Some(uuid) = gpu::try_compute_gpu_uuid_from_fuses(try_rd) {
        facts.uuid = uuid;
    }
    facts.gp100_pdi = gpu::pdi_fuse_offsets(facts).and_then(|(low, high)| {
        gpu::gp100_pdi_from_fuses(try_rd(u64::from(low))?, try_rd(u64::from(high))?)
    });
    facts.l2_layout = super::l2_layout::L2Layout::read(facts.arch()[0], try_rd);
    facts.thermal_event_regs = nvml_ctrl::ThermalEventRegs::read_with(try_rd);
    let boot0 = facts.boot0;
    let clock = |register: u64, old: u32| {
        try_rd(register)
            .and_then(|value| crate::gpu::nafll_clock::decode_nafll_khz(boot0, value))
            .unwrap_or(old)
    };
    facts.live_gpc_khz = clock(0x13_2a58, facts.live_gpc_khz);
    facts.live_xbar_khz = clock(0x13_6458, facts.live_xbar_khz);
    facts.live_sys_khz = clock(0x13_6e58, facts.live_sys_khz);
    facts.live_nvd_khz = clock(0x13_6658, facts.live_nvd_khz);
    if let Some(coefficient) = try_rd(0x90_9250).filter(|value| !bad(*value))
        && let Ok(Some(khz)) = crate::gpu::hbm_clock::gp100_live_mclk_khz_status(coefficient)
    {
        facts.live_mclk_khz = khz;
        facts.live_mclk_observed = true;
        facts.mclk_state = crate::gpu::telemetry_validity::State::Valid;
    }
}

/// A node with one open, started P100 for each GPU id.
fn p100_node(ids: &[u32], board: &Board) -> Box<Node> {
    let mut node = Box::new(Node::new());
    for (index, &gpu_id) in ids.iter().enumerate() {
        let minor = index as u32;
        node.gpus
            .add(Gpu {
                card: CardInfo {
                    valid: 0,
                    pci_info: PciInfo {
                        domain: gpu_id >> 16,
                        bus: (gpu_id >> 8) as u8,
                        slot: gpu_id as u8,
                        function: 0,
                        vendor_id: 0x10de,
                        device_id: 0x15f8,
                    },
                    gpu_id,
                    interrupt_line: 0,
                    reg_address: 0,
                    reg_size: 0x100_0000,
                    fb_address: 0,
                    fb_size: VRAM_BYTES,
                    minor_number: minor,
                    dev_name: [0; 10],
                },
                extra: 0,
                excluded: false,
                attached: None,
                facts: Some(GpuFacts::new(GP100, P100_PCI, 0x118f_10de, 0xa1)),
                opens: 0,
            })
            .unwrap();
        node.gpu_open(minor).unwrap();
        let mut values = [UNREADABLE; node::ATTACH_REGISTERS.len()];
        for (at, value) in values.iter_mut().enumerate() {
            let known = match at {
                // The display fuse pair of `Gp100Subdevice`.
                0 => Some(0xa),
                1 => Some(1),
                node::ATTACH_FB..node::ATTACH_VGX_FUSE => Some(FB_WORDS[at - node::ATTACH_FB]),
                _ => None,
            };
            if let Some(register) = node.gpu_attach_register(minor, at) {
                *value = board
                    .read(u64::from(register))
                    .or(known)
                    .unwrap_or(UNREADABLE);
            }
        }
        node.gpu_attach_registers(minor, &values).unwrap();
        let facts = node.gpus.facts_mut(gpu_id).unwrap();
        known_facts(facts);
        read_facts(facts, board);
    }
    node
}

// ---- The replay ----

/// This node's answer to one recorded control.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Ours {
    Answer {
        status: u32,
        output: Vec<u8>,
    },
    /// The reason why the control was not sent.
    NotSent(String),
    Panicked,
}

/// One recorded control and this node's answer to it.
#[derive(Clone, Debug)]
struct Exchange {
    /// The index in `Outcome::programs`.
    program: usize,
    /// The class of the object it was sent to, and the GPU of that object.
    class: u32,
    gpu: Option<usize>,
    input: Vec<u8>,
    status: u32,
    output: Vec<u8>,
    /// The recorder left out the end of the parameters: zeros were sent for it, and it was not compared.
    cut: bool,
    /// The recorder kept what the pointers name; it stands at the end of `input` and `output`.
    pointers: bool,
    ours: Ours,
}

struct Object {
    client: u32,
    parent: u32,
    handle: u32,
    class: u32,
    gpu: Option<usize>,
    made: bool,
}

/// How often stock made an object of a class, and what this node said.
#[derive(Default)]
struct Allocations {
    programs: BTreeSet<usize>,
    stock_made: usize,
    stock_refused: usize,
    ours: BTreeMap<String, usize>,
}

#[derive(Default)]
struct Outcome {
    /// The name of each recording and whether it is a CUDA program.
    programs: Vec<(String, bool)>,
    exchanges: BTreeMap<u32, Vec<Exchange>>,
    allocations: BTreeMap<u32, Allocations>,
    /// Per program: classes that were made on one side only, or refused with another status.
    refusals: BTreeMap<usize, BTreeSet<String>>,
    notes: Vec<String>,
}

impl Outcome {
    /// The index of a program; the processes of one share it.
    fn program(&mut self, name: &str, cuda: bool) -> usize {
        let at = self.programs.iter().position(|(known, _)| known == name);
        let at = at.unwrap_or_else(|| {
            self.programs.push((name.to_string(), false));
            self.programs.len() - 1
        });
        self.programs[at].1 |= cuda;
        at
    }
}

struct Machine {
    node: Box<Node>,
    os: CaptureOs,
    engine: RecordingEngine,
    who: Caller,
    /// Recorded client handle -> handle of this node.
    clients: BTreeMap<u32, u32>,
    objects: Vec<Object>,
    /// Controls on a handle that more than one client has: the newest object was taken.
    ambiguous: usize,
    /// What the last ioctl wrote to addresses of the caller by itself (0x101 and 0x202).
    written: Vec<(u64, Vec<u8>)>,
}

impl Machine {
    /// One ioctl; `None` when the code under test panicked.
    fn run(
        &mut self,
        escape: u32,
        top: &mut [u8],
        params: &mut Vec<u8>,
        nested: &mut [u8],
    ) -> Option<i32> {
        let call = Call {
            caller: self.who,
            escape,
            control_node: true,
        };
        let (node, os, engine) = (&mut self.node, &mut self.os, &mut self.engine);
        let mut writes = UserWrites::default();
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            match node.prepare(&call, top) {
                Step::Finish(result) => result,
                Step::Copy { len, .. } => {
                    if params.len() < len {
                        params.resize(len, 0);
                    }
                    let block = &mut params[..len];
                    node.execute_test_ioctl(os, engine, &call, top, block, nested, &mut writes)
                }
            }
        }))
        .ok();
        self.written = (0..writes.count)
            .map(|index| (writes.writes[index].address, writes.text(index).to_vec()))
            .collect();
        result
    }

    /// The bytes with this node's client handles in place of the recorded ones. Recorded requests and replies both
    /// go through this, so that a handle is never a difference.
    fn translate(&self, bytes: &[u8]) -> Vec<u8> {
        let mut bytes = bytes.to_vec();
        for at in (0..bytes.len() / 4).map(|index| 4 * index) {
            if let Some(&ours) = self.clients.get(&word(&bytes, at)) {
                put(&mut bytes, at, ours);
            }
        }
        bytes
    }

    /// The newest object with this handle, and whether another client has one too.
    fn find(&self, handle: u32) -> Option<(usize, bool)> {
        let at = self.objects.iter().rposition(|o| o.handle == handle)?;
        let client = self.objects[at].client;
        let shared = self
            .objects
            .iter()
            .any(|o| o.handle == handle && o.client != client);
        Some((at, shared))
    }

    /// Forgets an object and everything below it: at its `free` line, or, with the older recorder that has none, when
    /// the handle is given again.
    fn drop_object(&mut self, client: u32, handle: u32) {
        let mut gone = BTreeSet::from([handle]);
        loop {
            let before = gone.len();
            for object in &self.objects {
                if object.client == client && gone.contains(&object.parent) {
                    gone.insert(object.handle);
                }
            }
            if gone.len() == before {
                break;
            }
        }
        let known = self
            .objects
            .iter()
            .any(|o| o.client == client && o.handle == handle && o.made);
        self.objects
            .retain(|o| o.client != client || !gone.contains(&o.handle));
        if known || handle == client {
            let Some(ours) = self.clients.get(&client).copied() else {
                return;
            };
            let mut top = [0u8; 16];
            put(&mut top, 0, ours);
            put(&mut top, 4, ours);
            put(&mut top, 8, if handle == client { ours } else { handle });
            self.run(escape::RM_FREE, &mut top, &mut Vec::new(), &mut []);
        }
    }

    fn new_client(&mut self, handle: u32) -> String {
        if handle == 0 {
            // 0 in the table of clients would change every zero of the requests.
            return "the recording does not have its handle".into();
        }
        if self.clients.contains_key(&handle) {
            self.drop_object(handle, handle);
            self.clients.remove(&handle);
        }
        let mut top = [0u8; 0x30];
        let result = self.run(escape::RM_ALLOC, &mut top, &mut Vec::new(), &mut []);
        if result == Some(0) && word(&top, 40) == 0 {
            self.clients.insert(handle, word(&top, 8));
        }
        answer_text(result, word(&top, 40))
    }

    /// The parameters of an allocation when the recording does not hold them: zeros, and what the class cannot be made
    /// without. The address space is the newest one of the client, and the context share the newest one of the group.
    /// `hint` is the GPU number of a device, or the engine of a channel group.
    fn default_parameters(&self, object: &Object, hint: Option<usize>, len: usize) -> Vec<u8> {
        let ours = self.clients[&object.client];
        let newest = |class: u32, parent: Option<u32>| {
            let mut all = self.objects.iter().rev();
            all.find(|o| {
                o.client == object.client
                    && o.class == class
                    && o.made
                    && parent.is_none_or(|parent| o.parent == parent)
            })
            .map_or(0, |o| o.handle)
        };
        let hint = |default: u32| hint.map_or(default, |hint| hint as u32);
        let fields = match object.class {
            gpu::CLASS_DEVICE => std::vec![(0, hint(0)), (4, ours), (48, 2)],
            channel::CLASS_GROUP => {
                std::vec![(8, newest(vaspace::CLASS_VASPACE, None)), (12, hint(1))]
            }
            channel::CLASS_SHARE => std::vec![(0, newest(vaspace::CLASS_VASPACE, None))],
            channel::CLASS_CHANNEL_PASCAL => {
                let group = self
                    .find(object.parent)
                    .is_some_and(|(at, _)| self.objects[at].class == channel::CLASS_GROUP);
                let share = newest(channel::CLASS_SHARE, Some(object.parent));
                // A channel of a group takes the address space of the group.
                let space = if group {
                    0
                } else {
                    newest(vaspace::CLASS_VASPACE, None)
                };
                // The GPFIFO of `ChannelParams::workload`.
                let mut fields = std::vec![(8, 0x40_0000), (0xc, 2), (0x10, 0x400)];
                fields.extend([(0x18, share), (0x1c, space)]);
                fields
            }
            event::CLASS_OS_EVENT => std::vec![(0, ours), (8, object.class), (16, 1)],
            _ => Vec::new(),
        };
        let mut params = std::vec![0u8; len];
        for (offset, value) in fields {
            if offset + 4 <= len {
                put(&mut params, offset, value);
            }
        }
        params
    }

    /// Makes an object and gives what this node said. `kept`: stock made it. Else it is freed again.
    fn new_object(
        &mut self,
        (parent, handle, class): (u32, u32, u32),
        hint: Option<usize>,
        recorded: Option<&AllocParams>,
        kept: bool,
    ) -> String {
        let is_client = self.clients.contains_key(&parent);
        let above = self.find(parent).map(|(at, _)| &self.objects[at]);
        let (client, parent_gpu, parent_made) = match above {
            _ if is_client => (parent, None, true),
            Some(object) => (object.client, object.gpu, object.made),
            None => return "its parent is not in the recording".into(),
        };
        if kept {
            self.drop_object(client, handle);
        }
        let gpu = if class == gpu::CLASS_DEVICE {
            hint
        } else {
            parent_gpu
        };
        let mut object = Object {
            client,
            parent,
            handle,
            class,
            gpu,
            made: false,
        };
        let text = if !parent_made {
            "its parent could not be made".into()
        } else {
            let ours = self.clients[&client];
            let len = super::abi::parameter_size(class, true).map_or(0, |len| len as usize);
            let default = self.default_parameters(&object, hint, len);
            let mut allocate = |size: usize, mut params: Vec<u8>| {
                let mut top = [0u8; 0x30];
                put(&mut top, 0, ours);
                put(&mut top, 4, if is_client { ours } else { parent });
                put(&mut top, 8, handle);
                put(&mut top, 12, class);
                put(&mut top, 16, if params.is_empty() { 0 } else { 0x1000 });
                put(&mut top, 32, size as u32);
                let result = self.run(escape::RM_ALLOC, &mut top, &mut params, &mut []);
                let made = result == Some(0) && word(&top, 40) == 0;
                (made, answer_text(result, word(&top, 40)))
            };
            let first = recorded.map(|recorded| {
                let mut params = recorded.bytes.clone();
                if recorded.size == 0 {
                    params.truncate(len);
                }
                allocate(recorded.size, params)
            });
            let (made, text) = match first {
                Some((made, text)) if made || !kept => (made, text),
                first => {
                    let (made, text) = allocate(0, default);
                    let refused =
                        first.map(|(_, first)| format!("{first}, with default parameters {text}"));
                    (made, refused.unwrap_or(text))
                }
            };
            object.made = made;
            if object.made && class == vaspace::CLASS_VASPACE {
                // What the UVM driver does for an address space before a channel uses it.
                let directory = PageDir {
                    address: 0x3_0000_0000,
                    entries: 4,
                    sysmem: false,
                };
                let _ = self
                    .node
                    .classes
                    .set_page_directory(ours, handle, Some(directory));
            }
            text
        };
        if kept {
            self.objects.push(object);
        } else if object.made {
            let mut top = [0u8; 16];
            for (offset, value) in [(0, self.clients[&client]), (8, handle)] {
                put(&mut top, offset, value);
            }
            self.run(escape::RM_FREE, &mut top, &mut Vec::new(), &mut []);
        }
        text
    }

    /// Recorded parameters with what their pointers name behind them, as this node would have them.
    fn whole(&self, params: &[u8], behind: impl Iterator<Item = Vec<u8>>) -> Vec<u8> {
        let mut bytes = params.to_vec();
        for mut piece in behind {
            bytes.resize(bytes.len().next_multiple_of(4), 0);
            bytes.append(&mut piece);
        }
        self.translate(&bytes)
    }

    fn control(
        &mut self,
        object: u32,
        cmd: u32,
        input: &[u8],
        size: usize,
        pointers: &[Pointer],
    ) -> (u32, Option<usize>, Ours) {
        let (ours, target, class, gpu) = if let Some(ours) = self.clients.get(&object).copied() {
            (ours, ours, 0, None)
        } else {
            let Some((at, shared)) = self.find(object) else {
                let text = "the object is not in the recording";
                return (u32::MAX, None, Ours::NotSent(text.into()));
            };
            self.ambiguous += usize::from(shared);
            let found = &self.objects[at];
            if !found.made {
                let text = format!("no object of class {:#06x} here", found.class);
                return (found.class, found.gpu, Ours::NotSent(text));
            }
            (self.clients[&found.client], object, found.class, found.gpu)
        };
        if KERNEL_ANSWERS.contains(&cmd) || (cmd == 0x2080_3801 && size == 4) {
            return (
                class,
                gpu,
                Ours::NotSent("the kernel crate answers it".into()),
            );
        }
        let mut sent = self.translate(input);
        sent.resize(size, 0);
        let mut params = sent.clone();
        let mut top = [0u8; 0x20];
        put(&mut top, 0, ours);
        put(&mut top, 4, target);
        put(&mut top, 8, cmd);
        put(&mut top, 16, if size == 0 { 0 } else { 0x1000 });
        put(&mut top, 24, size as u32);
        let plan = Node::nested_plan(&top, &params);
        let mut nested = std::vec![0u8; plan.as_ref().map_or(0, |plan| plan.len)];
        let address = |pointer: &Pointer| quad(input, pointer.at);
        for pointer in pointers {
            if plan
                .as_ref()
                .is_some_and(|plan| plan.input == address(pointer))
            {
                overlay(&mut nested, &self.translate(&pointer.before));
            }
        }
        let result = self.run(escape::RM_CONTROL, &mut top, &mut params, &mut nested);
        let Some(result) = result else {
            return (class, gpu, Ours::Panicked);
        };
        // A failed control leaves the caller's bytes as they were.
        let mut output = if result == 0 && Node::params_copy_out(escape::RM_CONTROL, &top) {
            params
        } else {
            sent
        };
        output.truncate(input.len());
        let status = if result == 0 {
            word(&top, 28)
        } else {
            // No RM status has this form.
            0xe000_0000 | result.unsigned_abs()
        };
        let behind = pointers.iter().map(|pointer| {
            let mut bytes = pointer.before.clone();
            if status == 0 {
                if plan
                    .as_ref()
                    .is_some_and(|plan| plan.output == address(pointer))
                {
                    overlay(&mut bytes, &nested);
                }
                for (to, text) in &self.written {
                    if *to == address(pointer) {
                        overlay(&mut bytes, text);
                    }
                }
            }
            bytes
        });
        let output = self.whole(&output, behind);
        (class, gpu, Ours::Answer { status, output })
    }
}

fn answer_text(result: Option<i32>, status: u32) -> String {
    match result {
        None => "panicked".into(),
        Some(0) => format!("{status:#x}"),
        Some(error) => format!("errno {error}"),
    }
}

fn replay(recording: Recording, board: &Board, admin: bool, outcome: &mut Outcome) {
    let (name, cuda, unreadable) = (recording.name, recording.cuda, recording.unreadable);
    let count = recording.events.len();
    let whole = recording.whole;
    let processes = if whole {
        let events = recording.events.into_iter().map(|(_, event)| event);
        std::vec![Process {
            events: events.collect()
        }]
    } else {
        split(recording.events)
    };
    let kind = if cuda { "CUDA" } else { "NVML" };
    // The newer recorder makes hundreds of files, so only a bad one is named.
    if !whole || unreadable != 0 {
        outcome.notes.push(format!(
            "{name}: {kind}, {count} events, {} processes, {unreadable} unreadable lines",
            processes.len(),
        ));
    }
    let program = outcome.program(&name, cuda);
    for process in &processes {
        replay_process(&process.events, program, whole, board, admin, outcome);
    }
}

fn replay_process(
    events: &[Event],
    mut program: usize,
    whole: bool,
    board: &Board,
    admin: bool,
    outcome: &mut Outcome,
) {
    let mut ids = gpu_ids(events);
    if ids.is_empty() {
        if !whole {
            let text = "    no GPU id in it, 0xb300 taken";
            outcome.notes.push(text.into());
        }
        ids.push(0xb300);
    }
    let mut machine = Machine {
        node: p100_node(&ids, board),
        os: CaptureOs::default(),
        engine: RecordingEngine::default(),
        who: Caller {
            owner: 1,
            pid: 0,
            admin,
            gpu_access: 0xff,
            pinned: false,
        },
        clients: BTreeMap::new(),
        objects: Vec::new(),
        ambiguous: 0,
        written: Vec::new(),
    };
    machine.engine.bar0 = board.regs.clone();
    let mut assumed = 0usize;
    for (at, event) in events.iter().enumerate() {
        match event {
            Event::Alloc {
                parent,
                handle,
                class,
                status,
                params,
            } => {
                let tally = outcome.allocations.entry(*class).or_default();
                tally.programs.insert(program);
                let kept = *status == 0;
                tally.stock_made += usize::from(kept);
                tally.stock_refused += usize::from(!kept);
                if !kept && (params.is_none() || escape::is_client_class(*class)) {
                    continue;
                }
                let known = machine.clients.contains_key(parent);
                if *class == gpu::CLASS_DEVICE && !known {
                    // Its client is older than the recording. Only a client can be above a device.
                    machine.new_client(*parent);
                }
                let mut text = if escape::is_client_class(*class) {
                    machine.new_client(*handle)
                } else {
                    let hint = match *class {
                        gpu::CLASS_DEVICE => {
                            let device = gpu_of_device(events, at, &ids);
                            assumed += usize::from(device.is_none());
                            device.or(Some(0))
                        }
                        channel::CLASS_GROUP => engine_of_group(events, at),
                        _ => None,
                    };
                    machine.new_object((*parent, *handle, *class), hint, params.as_ref(), kept)
                };
                let same = text == format!("{status:#x}");
                if !kept {
                    text = format!("{text} where stock says {status:#x}");
                }
                if whole && !same {
                    let refusals = outcome.refusals.entry(program).or_default();
                    refusals.insert(format!("class {class:04x}: {text}"));
                }
                *tally.ours.entry(text).or_default() += 1;
            }
            Event::Free { client, handle } => {
                machine.drop_object(*client, *handle);
                if client == handle {
                    machine.clients.remove(client);
                }
            }
            Event::Mark(name) => program = outcome.program(name, false),
            Event::Control {
                object,
                cmd,
                status,
                size,
                input,
                output,
                pointers,
            } => {
                let known = machine.clients.contains_key(object) || machine.find(*object).is_some();
                if *cmd < 0x1_0000 && !known {
                    // Only a client has these commands, so this is one from before the recording.
                    machine.new_client(*object);
                }
                let (class, gpu, ours) = machine.control(*object, *cmd, input, *size, pointers);
                let before = pointers.iter().map(|pointer| pointer.before.clone());
                let after = pointers.iter().map(|pointer| pointer.after.clone());
                outcome.exchanges.entry(*cmd).or_default().push(Exchange {
                    program,
                    class,
                    gpu,
                    input: machine.whole(input, before),
                    status: *status,
                    output: machine.whole(output, after),
                    cut: input.len() < *size,
                    pointers: whole,
                    ours,
                });
            }
        }
    }
    if machine.ambiguous + assumed != 0 {
        outcome.notes.push(format!(
            "    {} controls on a handle of two clients, {assumed} devices taken for the first GPU without a sign",
            machine.ambiguous
        ));
    }
}

// ---- The comparison ----

/// The letters of the module comment, the worst one first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Verdict {
    A,
    B,
    C,
    E,
    N,
    P,
    L,
    U,
    D,
}

/// The stock calls with one request: to the same class of object, on the same GPU, with the same bytes.
type Request<'a> = (u32, Option<usize>, &'a [u8]);
struct Replies<'a> {
    first: &'a [u8],
    calls: usize,
    /// The words that were not the same in all replies.
    changed: Vec<bool>,
}

fn request(call: &Exchange) -> Request<'_> {
    (call.class, call.gpu, &call.input)
}

fn stock_replies(calls: &[Exchange]) -> BTreeMap<Request<'_>, Replies<'_>> {
    let mut replies = BTreeMap::new();
    for call in calls.iter().filter(|call| call.status == 0) {
        let known = replies.entry(request(call)).or_insert_with(|| Replies {
            first: &call.output,
            calls: 0,
            changed: std::vec![false; call.output.len().div_ceil(4)],
        });
        known.calls += 1;
        let pairs = words(known.first).into_iter().zip(words(&call.output));
        for (changed, (first, this)) in known.changed.iter_mut().zip(pairs) {
            *changed |= first != this;
        }
    }
    replies
}

/// A word in which two replies with status 0 differ.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Difference {
    at: usize,
    stock: u32,
    ours: u32,
    /// Stock gives another value for the same request too, and this node gives a value of its own.
    live: bool,
}

/// Whether an 8-byte value of the request looks like an address of the recorded program.
fn has_address(input: &[u8]) -> bool {
    input.as_chunks::<8>().0.iter().any(|eight| {
        let value = u64::from_le_bytes(*eight);
        (0x5500_0000_0000..=0x7fff_ffff_ffff).contains(&value)
    })
}

fn judge(cmd: u32, call: &Exchange, replies: Option<&Replies>) -> (Verdict, Vec<Difference>) {
    let none = Vec::new();
    let (status, output) = match &call.ours {
        Ours::Answer { status, output } => (*status, output),
        Ours::NotSent(_) => return (Verdict::N, none),
        Ours::Panicked => return (Verdict::A, none),
    };
    let pointer = POINTER_COMMANDS.contains(&cmd) && !call.pointers;
    match (call.status, status) {
        (0, 0) => {}
        // What the pointer names was sent as zeros, so any refusal but "no such command" may come from that.
        (0, status) if pointer && status != status::NOT_SUPPORTED.0 => return (Verdict::P, none),
        (0, _) => return (Verdict::A, none),
        (_, 0) => return (Verdict::C, none),
        (stock, ours) if stock == ours && call.output == *output => return (Verdict::D, none),
        _ => return (Verdict::E, none),
    }
    let input = words(&call.input);
    let mut differences = Vec::new();
    for (at, (stock, ours)) in words(&call.output)
        .into_iter()
        .zip(words(output))
        .enumerate()
    {
        if stock != ours {
            // A word that this node left at 0, or as the caller had it, is no live value.
            let answered = ours != 0 && input.get(at) != Some(&ours);
            let live = answered && replies.is_some_and(|replies| replies.changed[at]);
            differences.push(Difference {
                at,
                stock,
                ours,
                live,
            });
        }
    }
    let verdict = if output.len() != call.output.len() || differences.iter().any(|d| !d.live) {
        Verdict::B
    } else if pointer || call.cut || !call.pointers && has_address(&call.input) {
        Verdict::P
    } else if !differences.is_empty() {
        Verdict::L
    } else if call.output == call.input {
        Verdict::U
    } else {
        Verdict::D
    };
    (verdict, differences)
}

/// One word over all calls of a command.
struct WordRow {
    /// The first pair, of a call where the word is not live if there is one.
    stock: u32,
    ours: u32,
    /// The index of a list entry in front of the value, if the command has such a list.
    before: u32,
    calls: usize,
    live: bool,
    /// A request was sent once, so nothing says whether the word changes on its own.
    once: bool,
    /// The word changes on its own in the replies to another request.
    changes_elsewhere: bool,
}

struct Row {
    cmd: u32,
    /// The calls of each program.
    programs: BTreeMap<usize, usize>,
    verdicts: BTreeMap<Verdict, usize>,
    /// The verdicts that each program met, and the programs that met the worst one.
    met: BTreeSet<(Verdict, usize)>,
    met_worst: BTreeSet<usize>,
    stock: BTreeSet<u32>,
    ours: BTreeSet<String>,
    words: BTreeMap<usize, WordRow>,
}

impl Row {
    fn new(cmd: u32, calls: &[Exchange]) -> Self {
        let mut row = Self {
            cmd,
            programs: BTreeMap::new(),
            verdicts: BTreeMap::new(),
            met: BTreeSet::new(),
            met_worst: BTreeSet::new(),
            stock: BTreeSet::new(),
            ours: BTreeSet::new(),
            words: BTreeMap::new(),
        };
        let replies = stock_replies(calls);
        let mut met = BTreeSet::new();
        for call in calls {
            let known = replies.get(&request(call));
            let (verdict, differences) = judge(cmd, call, known);
            *row.verdicts.entry(verdict).or_default() += 1;
            *row.programs.entry(call.program).or_default() += 1;
            met.insert((verdict, call.program));
            row.stock.insert(call.status);
            row.ours.insert(match &call.ours {
                Ours::Answer { status, .. } if *status >= 0xe000_0000 => {
                    format!("errno {}", status & 0xffff)
                }
                Ours::Answer { status, .. } => format!("{status:#x}"),
                Ours::NotSent(reason) => reason.clone(),
                Ours::Panicked => "panicked".into(),
            });
            let input = words(&call.input);
            for difference in differences {
                let at = difference.at;
                let changes = |replies: &Replies| replies.changed.get(at) == Some(&true);
                let word = row.words.entry(at).or_insert_with(|| WordRow {
                    stock: difference.stock,
                    ours: difference.ours,
                    before: at.checked_sub(1).map_or(0, |before| input[before]),
                    calls: 0,
                    live: difference.live,
                    once: false,
                    changes_elsewhere: replies.values().any(changes),
                });
                if word.live && !difference.live {
                    (word.stock, word.ours) = (difference.stock, difference.ours);
                    word.live = false;
                }
                word.once |= known.is_some_and(|known| known.calls == 1);
                word.calls += 1;
            }
        }
        let worst = row.worst();
        let at_worst = met.iter().filter(|(verdict, _)| *verdict == worst);
        row.met_worst = at_worst.map(|(_, program)| *program).collect();
        row.met = met;
        row
    }
    fn worst(&self) -> Verdict {
        *self.verdicts.keys().next().unwrap()
    }
    fn count(&self, verdict: Verdict) -> usize {
        self.verdicts.get(&verdict).copied().unwrap_or(0)
    }
    fn mark(&self, word: &WordRow) -> &'static str {
        match (word.live, word.once, word.changes_elsewhere) {
            (true, ..) => "live",
            (_, _, true) if word.ours == 0 => "ours 0, stock's changes",
            (_, _, true) => "changes in other calls",
            (_, true, _) => "sent once",
            _ => "stable",
        }
    }
}

// ---- The report ----

/// Commands whose replies are never shown.
fn is_private(cmd: u32) -> bool {
    // The internal VBIOS commands and the InfoROM ones.
    PRIVATE_COMMANDS.contains(&cmd) || matches!(cmd >> 8, 0x20_8022 | 0x20_8088)
}

/// The larger words of all private replies. They are hidden in the replies of other commands too.
fn secrets(outcome: &Outcome) -> BTreeSet<u32> {
    let mut secrets = BTreeSet::new();
    for (&cmd, calls) in &outcome.exchanges {
        for call in calls {
            let mut replies = std::vec![words(&call.output)];
            if let Ours::Answer { output, .. } = &call.ours {
                replies.push(words(output));
            }
            for reply in replies {
                if is_private(cmd) {
                    secrets.extend(&reply);
                } else if GPU_INFO_LISTS.contains(&cmd) {
                    let pdi = reply
                        .windows(2)
                        .filter(|pair| PDI_ENTRIES.contains(&(pair[0] & 0x7fff_ffff)));
                    secrets.extend(pdi.map(|pair| pair[1]));
                }
            }
        }
    }
    secrets.retain(|word| *word >= 0x1_0000);
    secrets
}

/// `cmd` and the name of it that a line of source text gives.
fn named_command(line: &str) -> Option<(u32, bool, String)> {
    let tokens = line
        .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .filter(|token| !token.is_empty());
    let number = |token: &str| {
        let digits = token.strip_prefix("0x")?.replace('_', "");
        u32::from_str_radix(digits.strip_suffix("u32").unwrap_or(&digits), 16).ok()
    };
    if let Some(rest) = line.trim_start().strip_prefix("pub const CMD_")
        && let Some((name, value)) = rest.split_once(": u32 = ")
    {
        let cmd = number(value.trim_end().trim_end_matches(';'))?;
        return Some((cmd, true, format!("CMD_{name}")));
    }
    let mut names = BTreeSet::new();
    let mut numbers = BTreeSet::new();
    for token in tokens {
        if token.starts_with("NV") && token.contains("_CTRL_CMD_") {
            names.insert(token);
        }
        numbers.extend(number(token));
    }
    // `NV2080_CTRL_CMD_..` has a number 0x2080xxxx. A line with two of either says nothing sure.
    let name = names.pop_first().filter(|_| names.is_empty())?;
    let class = u32::from_str_radix(name.get(2..6)?, 16).ok()?;
    numbers.retain(|cmd| cmd >> 16 == class && *cmd > 0x100);
    let cmd = numbers.pop_first().filter(|_| numbers.is_empty())?;
    Some((cmd, false, name.to_string()))
}

/// The command names that the sources of this driver hold.
fn command_names() -> BTreeMap<u32, String> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut folders = std::vec![root.join("src"), root.join("kernel")];
    let mut found = BTreeSet::new();
    while let Some(folder) = folders.pop() {
        for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                folders.push(path);
            } else if path.extension().is_some_and(|extension| extension == "rs") {
                let text = std::fs::read_to_string(&path).unwrap_or_default();
                found.extend(text.lines().filter_map(named_command));
            }
        }
    }
    // The last entry of a command stays: NVIDIA's name before one of this driver.
    let names = found.into_iter().rev();
    names.map(|(cmd, _, name)| (cmd, name)).collect()
}

fn joined<T>(items: impl IntoIterator<Item = T>, text: impl Fn(T) -> String) -> String {
    items.into_iter().map(text).collect::<Vec<_>>().join(", ")
}

/// Which programs need a command: every CUDA program needs it to start, or some, or only NVML.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Callers {
    EveryCuda,
    SomeCuda,
    Nvml,
}

struct Report<'a> {
    names: &'a BTreeMap<u32, String>,
    secrets: BTreeSet<u32>,
    /// Commands to show in full.
    detail: BTreeSet<u32>,
}

impl Report<'_> {
    fn name(&self, cmd: u32) -> &str {
        self.names.get(&cmd).map_or("?", String::as_str)
    }
    /// What this node has for the command.
    fn handler(cmd: u32) -> &'static str {
        if gpu::IMPLEMENTED.contains(&cmd) || client::IMPLEMENTED.contains(&cmd) {
            "body"
        } else if server::control_info(cmd).is_some() {
            "listed, no body"
        } else {
            "unknown"
        }
    }
    fn word(&self, value: u32) -> String {
        let text = value.to_le_bytes();
        if self.secrets.contains(&value) {
            "private".into()
        } else if text.iter().all(|c| c.is_ascii_graphic() || *c == b' ') {
            "text".into()
        } else {
            format!("{value:08x}")
        }
    }
    fn programs(outcome: &Outcome, programs: &BTreeSet<usize>) -> (Callers, String) {
        let all: Vec<_> = outcome.programs.iter().enumerate().collect();
        let cuda = || all.iter().filter(|(_, (_, cuda))| *cuda);
        let nvml: Vec<_> = all
            .iter()
            .filter(|(at, (_, cuda))| !cuda && programs.contains(at))
            .map(|(_, (name, _))| name.clone())
            .collect();
        let missing = cuda().filter(|(at, _)| !programs.contains(at)).count();
        let callers = match missing {
            0 if cuda().count() != 0 => Callers::EveryCuda,
            missing if missing < cuda().count() => Callers::SomeCuda,
            _ => Callers::Nvml,
        };
        let mut names = match callers {
            Callers::EveryCuda => std::vec!["every CUDA program".to_string()],
            _ => cuda()
                .filter(|(at, _)| programs.contains(at))
                .map(|(_, (name, _))| name.clone())
                .collect(),
        };
        names.extend(nvml);
        const MOST: usize = 8;
        if names.len() > MOST {
            let more = names.len() - MOST;
            names.truncate(MOST);
            names.push(format!("and {more} more"));
        }
        (callers, names.join(" "))
    }
    fn head(&self, outcome: &Outcome, row: &Row) -> String {
        let (cmd, name) = (row.cmd, self.name(row.cmd));
        let verdicts = joined(&row.verdicts, |(verdict, count)| {
            format!("{verdict:?} {count}")
        });
        let mut text = format!(
            "{:?} {cmd:08x} {name} | {} | stock {} | ours {} | {} | {verdicts}",
            row.worst(),
            Self::programs(outcome, &row.programs.keys().copied().collect()).1,
            joined(&row.stock, |status| format!("{status:#x}")),
            joined(&row.ours, String::clone),
            Self::handler(cmd),
        );
        if KERNEL_ADDS.contains(&cmd) {
            text += " | the kernel crate adds to it";
        }
        text
    }
    /// The words that differ, those next to each other in one line.
    fn differences(&self, row: &Row) -> Vec<String> {
        let full = self.detail.contains(&row.cmd);
        let (most_words, most_lines) = if full {
            (usize::MAX, usize::MAX)
        } else {
            (2, 16)
        };
        let mut ranges: Vec<Vec<(usize, &WordRow)>> = Vec::new();
        for (&at, word) in &row.words {
            match ranges.last_mut() {
                Some(range)
                    if range[range.len() - 1].0 + 1 == at
                        && row.mark(range[0].1) == row.mark(word) =>
                {
                    range.push((at, word))
                }
                _ => ranges.push(std::vec![(at, word)]),
            }
        }
        let mut lines = Vec::new();
        for range in ranges.iter().take(most_lines) {
            let (at, first) = range[0];
            let mark = row.mark(first);
            let calls = range.iter().map(|(_, word)| word.calls).max().unwrap();
            let len = range.len();
            let mut line = format!("+{:#06x} {len} words, {calls} calls, {mark}: ", 4 * at);
            let entry = first.before & 0x7fff_ffff;
            let list = GPU_INFO_LISTS.contains(&row.cmd);
            if is_private(row.cmd) || list && PDI_ENTRIES.contains(&entry) {
                line += "private";
            } else {
                let shown = || range.iter().take(most_words);
                line += "stock ";
                line += &joined(shown(), |(_, word)| self.word(word.stock));
                line += " / ours ";
                line += &joined(shown(), |(_, word)| self.word(word.ours));
                if len > most_words {
                    line += " ..";
                } else if len == 1 && first.before != 0 {
                    line += &format!(" (behind request word {})", self.word(first.before));
                }
            }
            lines.push(line);
        }
        if ranges.len() > most_lines {
            lines.push(format!("and {} more ranges", ranges.len() - most_lines));
        }
        lines
    }

    /// The words of a request or reply, 8 in a line, without the lines that hold only zeros.
    fn dump(&self, cmd: u32, bytes: &[u8]) -> Vec<String> {
        let words = words(bytes);
        let list = GPU_INFO_LISTS.contains(&cmd);
        let shown = |at: usize| {
            let entry = at.checked_sub(1).map_or(0, |before| words[before]);
            if is_private(cmd) || list && PDI_ENTRIES.contains(&(entry & 0x7fff_ffff)) {
                "private".to_string()
            } else {
                self.word(words[at])
            }
        };
        (0..words.len())
            .step_by(8)
            .map(|start| start..words.len().min(start + 8))
            .filter(|line| words[line.clone()].iter().any(|word| *word != 0))
            .map(|line| format!("  +{:#06x}: {}", 4 * line.start, joined(line, shown)))
            .collect()
    }
    /// The letters of the calls to each GPU: the PROM and the registers are those of one card.
    fn letters_of_gpus(&self, cmd: u32, calls: &[Exchange]) -> Vec<String> {
        let mut gpus: BTreeMap<usize, BTreeMap<Verdict, usize>> = BTreeMap::new();
        let replies = stock_replies(calls);
        for call in calls.iter().filter(|_| self.detail.contains(&cmd)) {
            if let Some(gpu) = call.gpu {
                let (verdict, _) = judge(cmd, call, replies.get(&request(call)));
                *gpus.entry(gpu).or_default().entry(verdict).or_default() += 1;
            }
        }
        let letter = |(verdict, count): (&Verdict, &usize)| format!("{verdict:?} {count}");
        gpus.iter()
            .map(|(gpu, letters)| format!("GPU {gpu}: {}", joined(letters, letter)))
            .collect()
    }
    /// Stock's replies to the calls that this node did not answer, each pair of request and reply once.
    fn refused(&self, cmd: u32, calls: &[Exchange]) -> Vec<String> {
        let mut seen = BTreeSet::new();
        let mut lines = Vec::new();
        for call in calls.iter().filter(|_| self.detail.contains(&cmd)) {
            let answered = matches!(call.ours, Ours::Answer { status: 0, .. });
            if answered || call.status != 0 || !seen.insert((&call.input, &call.output)) {
                continue;
            }
            let len = call.output.len();
            lines.push(format!("not answered here, {len} bytes, request:"));
            lines.extend(self.dump(cmd, &call.input));
            lines.push("stock's reply, other lines are 0:".into());
            lines.extend(self.dump(cmd, &call.output));
        }
        lines
    }

    /// What each program meets that differs, the commands of the fewest programs first, and the programs without any.
    fn per_program(&self, outcome: &Outcome, rows: &[Row]) -> Vec<String> {
        let mut lines = Vec::new();
        let mut equal = Vec::new();
        for (at, (name, _)) in outcome.programs.iter().enumerate() {
            let mut found: Vec<(usize, Verdict, &Row)> = Vec::new();
            for row in rows {
                // The verdicts of one program stand in order, the worst one first.
                let worst = row.met.iter().find(|(_, program)| *program == at);
                if let Some((verdict, _)) = worst.filter(|(verdict, _)| *verdict <= Verdict::N) {
                    found.push((row.programs.len(), *verdict, row));
                }
            }
            found.sort_by_key(|(programs, verdict, row)| (*programs, *verdict, row.cmd));
            let mut items: Vec<String> = found
                .iter()
                .map(|(_, verdict, row)| {
                    format!("{verdict:?} {:08x} {}", row.cmd, self.name(row.cmd))
                })
                .collect();
            items.extend(outcome.refusals.get(&at).into_iter().flatten().cloned());
            if items.is_empty() {
                equal.push(name.as_str());
            } else {
                lines.push(format!("{name}: {}", items.join("; ")));
            }
        }
        lines.push(format!("nothing differs: {}", equal.join(" ")));
        lines
    }

    fn text(&self, outcome: &Outcome) -> String {
        let rows: Vec<Row> = outcome
            .exchanges
            .iter()
            .map(|(cmd, calls)| Row::new(*cmd, calls))
            .collect();
        let mut lines = std::vec!["== Inputs ==".to_string()];
        lines.extend(outcome.notes.iter().cloned());
        lines.push("\n== Every command ==".into());
        for row in &rows {
            lines.push(self.head(outcome, row));
            let mut details = self.differences(row);
            let calls = &outcome.exchanges[&row.cmd];
            details.extend(self.letters_of_gpus(row.cmd, calls));
            details.extend(self.refused(row.cmd, calls));
            lines.extend(details.iter().map(|line| format!("    {line}")));
        }
        lines.push("\n== Objects ==".into());
        lines.push("class, made and refused by stock | programs | this node".into());
        for (class, tally) in &outcome.allocations {
            let (made, refused) = (tally.stock_made, tally.stock_refused);
            let ours = joined(&tally.ours, |(text, count)| format!("{text} ({count})"));
            let programs = Self::programs(outcome, &tally.programs).1;
            lines.push(format!(
                "{class:08x} {made} {refused} | {programs} | {ours}"
            ));
        }
        let mut section = |title: &str, wanted: &dyn Fn(&Row) -> bool| {
            let mut found: Vec<&Row> = rows.iter().filter(|row| wanted(row)).collect();
            found.sort_by_key(|row| core::cmp::Reverse(row.programs.values().sum::<usize>()));
            lines.push(format!("\n== {title}: {} commands ==", found.len()));
            lines.extend(found.iter().map(|row| self.head(outcome, row)));
        };
        let worst = |row: &Row, verdict: Verdict| row.worst() == verdict;
        for (callers, title) in [
            (Callers::EveryCuda, "A, every CUDA program"),
            (Callers::SomeCuda, "A, some CUDA programs"),
            (Callers::Nvml, "A, only nvidia-smi and NVML"),
        ] {
            section(title, &|row| {
                worst(row, Verdict::A) && Self::programs(outcome, &row.met_worst).0 == callers
            });
        }
        section("B, both answer 0, stable words differ", &|row| {
            worst(row, Verdict::B)
        });
        section("C, only this node answers 0", &|row| worst(row, Verdict::C));
        section("E, both refuse, but not the same way", &|row| {
            worst(row, Verdict::E)
        });
        section("N, not replayed", &|row| worst(row, Verdict::N));
        section("P, pointers", &|row| worst(row, Verdict::P));
        lines.push("\n== Per program: A, B, C, E and N, the rarest first ==".into());
        lines.extend(self.per_program(outcome, &rows));
        lines.push("\n== Commands (calls) per letter ==".into());
        use Verdict::*;
        for verdict in [A, B, C, E, N, P, L, U, D] {
            let commands = rows.iter().filter(|row| row.worst() == verdict).count();
            let calls: usize = rows.iter().map(|row| row.count(verdict)).sum();
            lines.push(format!("{verdict:?}: {commands} ({calls})"));
        }
        lines.join("\n")
    }
}

/// The code under test keeps large blocks on the stack, and a debug build builds the whole node there.
fn with_large_stack(work: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(256 << 20)
        .spawn(work)
        .unwrap()
        .join()
        .unwrap();
}

/// The recordings that a path stands for, each with the name of its program.
fn recordings(path: &std::path::Path) -> Vec<(String, std::path::PathBuf)> {
    let name = |path: &std::path::Path| {
        let name = path.file_name().unwrap_or_default();
        name.to_string_lossy().into_owned()
    };
    if !path.is_dir() {
        return std::vec![(name(path), path.to_path_buf())];
    }
    let mut paths: Vec<_> = std::fs::read_dir(path)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .collect();
    paths.sort();
    let mut found = Vec::new();
    for below in paths {
        if below.is_dir() {
            found.extend(recordings(&below));
        } else if below
            .extension()
            .is_some_and(|extension| extension == "log")
        {
            found.push((name(path), below));
        }
    }
    found
}

/// The comparison with real recordings; see the module comment.
#[test]
#[ignore = "needs recordings of NVIDIA's driver in NV_RS_STOCK_LOG"]
fn parity_replay_stock_recordings() {
    let Ok(paths) = std::env::var("NV_RS_STOCK_LOG") else {
        std::println!("NV_RS_STOCK_LOG is not set: nothing to compare");
        return;
    };
    with_large_stack(move || {
        let board = Board::from_environment();
        let admin = std::env::var("NV_RS_STOCK_ADMIN").is_ok_and(|value| value == "1");
        let detail = std::env::var("NV_RS_PARITY_DETAIL").unwrap_or_default();
        let mut outcome = Outcome::default();
        outcome.notes.push(format!(
            "PROM: {} bytes, registers: {}, recorded as root: {admin}",
            board.prom.len(),
            board.regs.len(),
        ));
        if !board.prom.is_empty() {
            // The answer of 0x2080a084; master gives 0x01000001 too when it cannot read it.
            let caps = nvml_ctrl::read_prom_boost_caps([0x130, 0], |offset| board.read(offset));
            outcome
                .notes
                .push(format!("boost flags in the PROM: {caps:x?}"));
            let table = read_ecc_table(|offset| board.read(offset));
            let errors = table.map(|table| table.iter().flatten().any(|count| *count != 0));
            outcome.notes.push(format!(
                "ECC counts in the PROM's InfoROM, any above 0: {errors:?}"
            ));
        }
        for path in paths.split(':').filter(|path| !path.is_empty()) {
            let files = recordings(std::path::Path::new(path));
            if files.len() != 1 {
                outcome
                    .notes
                    .push(format!("{path}: {} recordings", files.len()));
            }
            for (name, path) in files {
                let text = std::fs::read(path).unwrap();
                let recording = parse(&name, &String::from_utf8_lossy(&text));
                replay(recording, &board, admin, &mut outcome);
            }
        }
        let report = Report {
            names: &command_names(),
            secrets: secrets(&outcome),
            detail: detail.split(',').filter_map(hex_word).collect(),
        };
        std::println!("{}", report.text(&outcome));
        let missing = board.missing.borrow();
        std::println!(
            "\n== Registers asked for and not given: {} ==",
            missing.len()
        );
        std::println!("{}", joined(missing.iter(), |offset| format!("{offset:x}")));
    });
}

// ---- Tests of the tool, with made-up data ----

const CLIENT: u32 = 0xc1d0_0777;
const DEVICE: u32 = 0x5c00_0001;
const SUBDEVICE: u32 = 0x5c00_0002;
const GPU_ID: u32 = 0x4200;

fn hex(words: &[u32]) -> String {
    let bytes = words.iter().flat_map(|word| word.to_le_bytes());
    bytes.map(|byte| format!("{byte:02x}")).collect()
}
fn alloc_line(parent: u32, new: u32, class: u32, status: u32) -> String {
    format!("1.5 77 alloc parent {parent:08x} new {new:08x} class {class:08x} status {status:x} took 0.000010")
}
fn control_line(object: u32, cmd: u32, status: u32, input: &[u32], output: &[u32]) -> String {
    let (size, input, output) = (4 * input.len(), hex(input), hex(output));
    format!(
        "1.6 77 ctrl obj {object:08x} cmd {cmd:08x} size {size} status {status:x} took 0.000002 in {input} out {output}"
    )
}
fn exchange(input: &[u32], stock: &[u32], ours: (u32, &[u32])) -> Exchange {
    let bytes = |words: &[u32]| words.iter().flat_map(|word| word.to_le_bytes()).collect();
    Exchange {
        program: 0,
        class: gpu::CLASS_SUBDEVICE,
        gpu: Some(0),
        input: bytes(input),
        status: 0,
        output: bytes(stock),
        cut: false,
        pointers: false,
        ours: Ours::Answer {
            status: ours.0,
            output: bytes(ours.1),
        },
    }
}
fn report(outcome: &Outcome, names: &BTreeMap<u32, String>) -> String {
    let report = Report {
        names,
        secrets: secrets(outcome),
        detail: BTreeSet::new(),
    };
    report.text(outcome)
}

#[test]
fn parity_replay_reads_a_recording() {
    let text = [
        alloc_line(CLIENT, DEVICE, gpu::CLASS_DEVICE, 0),
        control_line(DEVICE, 0x80_0280, 0x56, &[1, 2], &[1, 3]),
        // Without parameters.
        control_line(DEVICE, 0x2080_0111, 0, &[], &[]),
        // Longer than the recorder keeps.
        "2 77 ctrl obj 1 cmd 2 size 8 status 0 took 0.1 in 00000000 out 00000000".into(),
        "2 77 ctrl obj 1 cmd 2 size 4 status 0 took 0.1 in 0000zz00 out 00000000".into(),
        "2 77 ctrl obj 1 cmd 2 size 4 status 0 took 0.1 in 00000000 out 0000".into(),
        "2 77 ctrl obj 1 cmd".into(),
        "2 77 nr 4a size 8".into(),
        "2 77 mem class 3e status 0".into(),
        String::new(),
    ]
    .join("\n");
    let recording = parse("made up", &text);
    assert_eq!(recording.unreadable, 3);
    assert!(!recording.cuda);
    assert_eq!(recording.events.len(), 4);
    assert_eq!(
        recording.events[0],
        (
            77,
            Event::Alloc {
                parent: CLIENT,
                handle: DEVICE,
                class: 0x80,
                status: 0,
                params: None,
            }
        )
    );
    assert_eq!(
        recording.events[1].1,
        Event::Control {
            object: DEVICE,
            cmd: 0x80_0280,
            status: 0x56,
            size: 8,
            input: std::vec![1, 0, 0, 0, 2, 0, 0, 0],
            output: std::vec![1, 0, 0, 0, 3, 0, 0, 0],
            pointers: Vec::new(),
        }
    );
    let sizes = |at: usize| match &recording.events[at].1 {
        Event::Control { size, input, .. } => (*size, input.len()),
        _ => panic!("not a control"),
    };
    assert_eq!(sizes(2), (0, 0));
    assert_eq!(sizes(3), (8, 4));
}

#[test]
fn parity_replay_splits_processes() {
    let alloc = |parent: u32, handle: u32, class: u32| Event::Alloc {
        parent,
        handle,
        class,
        status: 0,
        params: None,
    };
    let control = |object: u32| Event::Control {
        object,
        cmd: 0x2080_0111,
        status: 0,
        size: 0,
        input: Vec::new(),
        output: Vec::new(),
        pointers: Vec::new(),
    };
    let (first, second) = (CLIENT, CLIENT + 1);
    let events = std::vec![
        (10, alloc(0, first, 0x41)),
        (10, alloc(first, DEVICE, gpu::CLASS_DEVICE)),
        // A second thread of the first process, known by the client, and a third one that names only the device.
        (11, control(first)),
        (12, control(DEVICE)),
        // Another process with the same object handle.
        (20, alloc(0, second, 0x41)),
        (20, alloc(second, DEVICE, gpu::CLASS_DEVICE)),
        (21, control(DEVICE)),
        (12, control(DEVICE)),
        (10, control(DEVICE)),
    ];
    let of = |threads: &[u32]| {
        let own = events.iter().filter(|(thread, _)| threads.contains(thread));
        own.map(|(_, event)| event.clone()).collect::<Vec<_>>()
    };
    let processes = split(events.clone());
    assert_eq!(processes.len(), 2);
    assert_eq!(processes[0].events, of(&[10, 11, 12]));
    assert_eq!(processes[1].events, of(&[20, 21]));
}

#[test]
fn parity_replay_judges_replies() {
    const CMD: u32 = 0x2080_0142;
    const POINTER: u32 = 0x2080_0123;
    let alone = |cmd: u32, call: Exchange| {
        let calls = [call];
        let replies = stock_replies(&calls);
        judge(cmd, &calls[0], replies.get(&request(&calls[0]))).0
    };
    assert_eq!(
        alone(CMD, exchange(&[0, 0], &[5, 0], (0, &[5, 0]))),
        Verdict::D
    );
    assert_eq!(
        alone(CMD, exchange(&[0, 0], &[5, 0], (0, &[6, 0]))),
        Verdict::B
    );
    assert_eq!(
        alone(CMD, exchange(&[0, 0], &[5, 0], (0x56, &[0, 0]))),
        Verdict::A
    );
    // A reply that is the request in both.
    assert_eq!(
        alone(CMD, exchange(&[5, 0], &[5, 0], (0, &[5, 0]))),
        Verdict::U
    );
    // The words agree, but not what the pointer names. A command that is missing is a gap all the same.
    assert_eq!(
        alone(POINTER, exchange(&[0, 0], &[5, 0], (0, &[5, 0]))),
        Verdict::P
    );
    assert_eq!(
        alone(POINTER, exchange(&[0, 0], &[5, 0], (0x1f, &[0, 0]))),
        Verdict::P
    );
    assert_eq!(
        alone(POINTER, exchange(&[0, 0], &[5, 0], (0x56, &[0, 0]))),
        Verdict::A
    );
    let address = [0x1234_5678, 0x7ffc];
    assert_eq!(
        alone(CMD, exchange(&address, &[5, 0], (0, &[5, 0]))),
        Verdict::P
    );
    assert_eq!(
        alone(CMD, exchange(&address, &[5, 0], (0x1f, &address))),
        Verdict::A
    );
    let mut refused = exchange(&[0, 0], &[0, 0], (0, &[0, 0]));
    refused.status = 0x56;
    assert_eq!(alone(CMD, refused.clone()), Verdict::C);
    for (status, verdict) in [(0x56, Verdict::D), (0x1f, Verdict::E)] {
        let output = refused.input.clone();
        refused.ours = Ours::Answer { status, output };
        assert_eq!(alone(CMD, refused.clone()), verdict);
    }

    // Without its end a reply is never equal.
    let mut cut = exchange(&[0, 0], &[5, 0], (0, &[5, 0]));
    cut.cut = true;
    assert_eq!(alone(CMD, cut), Verdict::P);

    // Word 0 changes on its own, word 1 does not.
    let calls = |ours: &[u32]| {
        [
            exchange(&[0, 9], &[5, 7], (0, ours)),
            exchange(&[0, 9], &[6, 7], (0, ours)),
        ]
    };
    let worst = |calls: &[Exchange]| Row::new(CMD, calls).worst();
    assert_eq!(worst(&calls(&[8, 7])), Verdict::L);
    assert_eq!(worst(&calls(&[8, 6])), Verdict::B);
    // No value of this node: 0, or what the caller had there.
    assert_eq!(worst(&calls(&[0, 7])), Verdict::B);
    let mut echo = calls(&[3, 7]);
    for call in &mut echo {
        call.input[0] = 3;
    }
    assert_eq!(worst(&echo), Verdict::B);
    // Another GPU, another object class or another request is no proof that a word is live.
    for change in [
        |call: &mut Exchange| call.gpu = Some(1),
        |call: &mut Exchange| call.class = gpu::CLASS_DEVICE,
        |call: &mut Exchange| call.input[4] = 1,
    ] {
        let mut calls = calls(&[8, 7]);
        change(&mut calls[1]);
        assert_eq!(worst(&calls), Verdict::B);
    }
}

#[test]
fn parity_replay_hides_what_names_a_card() {
    const SECRET: [u32; 2] = [0xdead_be01, 0xdead_be02];
    let mut outcome = Outcome::default();
    let mut add = |cmd: u32, call: Exchange| {
        outcome.exchanges.insert(cmd, std::vec![call]);
    };
    // The UUID, and another command that holds a part of it.
    add(0x2080_014a, exchange(&[0; 2], &SECRET, (0, &[0; 2])));
    add(
        0x2080_0999,
        exchange(&[0; 2], &[7, SECRET[1]], (0, &[8, 0])),
    );
    // The PDI entry of the property list and an entry that is no secret.
    let list = [2, 0x23, 0, 0x11, 0];
    let reply = [2, 0x23, 0xdead_be03, 0x11, 0x77];
    add(0x2080_0102, exchange(&list, &reply, (0, &list)));
    // Text, and more than two words in a row.
    let text = u32::from_le_bytes(*b"GPU-");
    add(0x2080_0998, exchange(&[0; 2], &[text, 0], (0, &[0; 2])));
    let long = [0x101, 0x102, 0x103, 0x104];
    add(0x2080_0997, exchange(&[0; 4], &long, (0, &[0; 4])));
    let text = report(&outcome, &BTreeMap::new());
    assert!(!text.contains("deadbe"), "{text}");
    assert!(!text.contains("2d555047"), "{text}");
    assert!(!text.contains("00000103"), "{text}");
    assert!(
        text.contains("+0x0000 2 words, 1 calls, sent once: private"),
        "{text}"
    );
    assert!(
        text.contains("stock 00000007, private / ours 00000008, 00000000"),
        "{text}"
    );
    assert!(
        text.contains("stock 00000077 / ours 00000000 (behind request word 00000011)"),
        "{text}"
    );
    assert!(
        text.contains("stock 00000101, 00000102 / ours 00000000, 00000000 .."),
        "{text}"
    );
}

#[test]
fn parity_replay_shows_refused_calls_on_request() {
    let mut outcome = Outcome::default();
    let refused = (status::NOT_SUPPORTED.0, &[][..]);
    let mut reply = [0; 20];
    (reply[0], reply[17]) = (0x11, 0x0012_d687);
    let call = exchange(&[0x11, 0, 0], &reply, refused);
    outcome
        .exchanges
        .insert(0x2080_0999, std::vec![call.clone(), call]);
    // The PDI entry of the property list, and a command that is private as a whole.
    let list = [2, 0x23, 0xdead_be03, 0x11, 0x77];
    let call = exchange(&[2, 0x23, 0, 0x11, 0], &list, refused);
    outcome.exchanges.insert(0x2080_0102, std::vec![call]);
    let call = exchange(&[0], &[0x1234], refused);
    outcome.exchanges.insert(0x2080_014a, std::vec![call]);
    let names = BTreeMap::new();
    assert!(!report(&outcome, &names).contains("0012d687"));
    let text = Report {
        names: &names,
        secrets: secrets(&outcome),
        detail: BTreeSet::from([0x2080_0999, 0x2080_0102, 0x2080_014a]),
    }
    .text(&outcome);
    let shown = "    not answered here, 80 bytes, request:
      +0x0000: 00000011, 00000000, 00000000
    stock's reply, other lines are 0:
      +0x0000: 00000011, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000
      +0x0040: 00000000, 0012d687, 00000000, 00000000
";
    assert_eq!(text.matches(shown).count(), 1, "{text}");
    assert!(text.contains("    GPU 0: A 2\n"), "{text}");
    assert!(!text.contains("deadbe03"), "{text}");
    assert!(
        text.contains("+0x0000: 00000002, 00000023, private, 00000011, 00000077"),
        "{text}"
    );
    assert!(!text.contains("00001234"), "{text}");
}

#[test]
fn parity_replay_finds_command_names() {
    let name = |line: &str| named_command(line).map(|(cmd, _, name)| (cmd, name));
    let found = |cmd: u32, name: &str| Some((cmd, name.to_string()));
    assert_eq!(
        name("    0x2080_0124, // NV2080_CTRL_CMD_GPU_GET_ENGINE_CLASSLIST"),
        found(0x2080_0124, "NV2080_CTRL_CMD_GPU_GET_ENGINE_CLASSLIST")
    );
    assert_eq!(
        name("pub const CMD_GPU_GET_ID: u32 = 0x2080_0142;"),
        found(0x2080_0142, "CMD_GPU_GET_ID")
    );
    assert_eq!(
        name("// NV2080_CTRL_CMD_GPU_GET_ID (0x2080_0142) or 0x2080_0143"),
        None
    );
    assert_eq!(
        name("// NV2080_CTRL_CMD_GPU_GET_ID is not 0x0080_0142"),
        None
    );
    assert!(command_names().len() > 1000);
}

#[test]
fn parity_replay_replays_a_recording() {
    with_large_stack(|| {
        const MISSING: u32 = 0x2080_ffee;
        let get_id = |status: u32, reply: u32| {
            control_line(SUBDEVICE, gpu::CMD_GPU_GET_ID, status, &[0], &[reply])
        };
        let none = [client::INVALID_ID; 32];
        let mut ids = none;
        ids[0] = 0x4100;
        ids[1] = GPU_ID;
        let text = [
            alloc_line(0, CLIENT, 0x41, 0),
            control_line(CLIENT, client::CMD_ATTACHED_IDS, 0, &none, &ids),
            alloc_line(CLIENT, DEVICE, gpu::CLASS_DEVICE, 0),
            alloc_line(DEVICE, SUBDEVICE, gpu::CLASS_SUBDEVICE, 0),
            get_id(0, GPU_ID),
            get_id(0x56, 0),
            control_line(SUBDEVICE, MISSING, 0, &[0], &[1]),
            // An object that stock refused is not made, and one of an unknown class cannot be made.
            alloc_line(SUBDEVICE, 0x5c00_0003, 0xfff0, 0x22),
            alloc_line(SUBDEVICE, 0x5c00_0004, 0xfff1, 0),
            control_line(0x5c00_0004, 0xfff1_0101, 0, &[0], &[1]),
            // A handle that was given twice: the device and what is below it are made again.
            alloc_line(CLIENT, DEVICE, gpu::CLASS_DEVICE, 0),
            alloc_line(DEVICE, SUBDEVICE, gpu::CLASS_SUBDEVICE, 0),
            get_id(0, 0x4100),
        ]
        .join("\n");
        let recording = parse("made up", &text);
        let mut outcome = Outcome::default();
        replay(recording, &Board::default(), false, &mut outcome);
        let count = |cmd: u32| Row::new(cmd, &outcome.exchanges[&cmd]).verdicts;
        // The two equal answers are from the two GPUs, so the device numbers were right.
        assert_eq!(
            count(gpu::CMD_GPU_GET_ID),
            BTreeMap::from([(Verdict::C, 1), (Verdict::D, 2)]),
            "{:?}",
            outcome.exchanges[&gpu::CMD_GPU_GET_ID]
        );
        assert_eq!(count(MISSING), BTreeMap::from([(Verdict::A, 1)]));
        assert_eq!(count(0xfff1_0101), BTreeMap::from([(Verdict::N, 1)]));
        assert_eq!(
            count(client::CMD_ATTACHED_IDS),
            BTreeMap::from([(Verdict::D, 1)])
        );
        assert_eq!(outcome.allocations[&0xfff0].stock_refused, 1);
        assert_eq!(outcome.allocations[&0x80].ours["0x0"], 2);
        assert_eq!(outcome.allocations[&0x2080].ours["0x0"], 2);
        let text = report(&outcome, &command_names());
        assert!(
            text.contains("== A, only nvidia-smi and NVML: 1 commands =="),
            "{text}"
        );
        assert!(
            text.contains("A 2080ffee ? | made up | stock 0x0 | ours 0x56 | unknown"),
            "{text}"
        );
    });
}

/// The lines of the newer recorder: parameters of allocations, frees, marks, and what pointers name.
#[test]
fn parity_replay_reads_whole_recordings() {
    with_large_stack(|| {
        const LIST: u32 = 0x7f00_1000;
        let caps = |status: u32, after: &str| {
            // NV0080_CTRL_CMD_HOST_GET_CAPS: the size of the table and its address.
            let line = control_line(
                DEVICE,
                0x80_1401,
                status,
                &[3, 0, LIST, 0],
                &[3, 0, LIST, 0],
            );
            format!("{line} ptr 8 0000000011 {after}")
        };
        let device = |handle: u32, number: u32, status: u32| {
            let mut params = [0; 14];
            params[0] = number;
            let line = alloc_line(CLIENT, handle, gpu::CLASS_DEVICE, status);
            format!("{line} psize 56 in {0} out {0}", hex(&params))
        };
        let mut ids = [client::INVALID_ID; 32];
        let none = hex(&ids);
        ids[..2].copy_from_slice(&[0x4100, GPU_ID]);
        let ids = hex(&ids);
        let free = |handle: u32| {
            format!("1.7 77 free root {CLIENT:08x} parent {CLIENT:08x} old {handle:08x} status 0 took 0.000001")
        };
        let text = [
            "1 77 proc pid 77 ppid 1 args made up".to_string(),
            alloc_line(0, CLIENT, 0x41, 0) + " psize 0 in - out -",
            format!(
                "1.6 77 ctrl obj {CLIENT:08x} cmd {:08x} size 128 status 0 took 0.000002 in {none} out {ids}",
                client::CMD_ATTACHED_IDS
            ),
            "1.6 77 mark question(1, 2) and more".into(),
            device(DEVICE, 1, 0),
            alloc_line(DEVICE, SUBDEVICE, gpu::CLASS_SUBDEVICE, 0) + " psize 4 in 00000000 out 00000000",
            control_line(SUBDEVICE, gpu::CMD_GPU_GET_ID, 0, &[0], &[GPU_ID]),
            "1.6 77 mark caps()".into(),
            caps(0, "ffffff0011"),
            caps(0, "="),
            "1.6 77 mark refused()".into(),
            // A number that no GPU has, and an unknown class: both refused.
            device(DEVICE + 0x100, 7, 0x1f),
            alloc_line(SUBDEVICE, 0x5c00_0003, 0xfff0, 0x22) + " psize 0 in - out -",
            "1.6 77 mark freed()".into(),
            free(DEVICE),
            control_line(SUBDEVICE, gpu::CMD_GPU_GET_ID, 0x57, &[0], &[0]),
        ]
        .join("\n");
        let recording = parse("made up", &text);
        assert!(recording.whole);
        assert_eq!(recording.unreadable, 0);
        let mut outcome = Outcome::default();
        replay(recording, &Board::default(), false, &mut outcome);
        let names: Vec<&str> = outcome
            .programs
            .iter()
            .map(|(name, _)| name.as_str())
            .collect();
        assert_eq!(names, ["made up", "question", "caps", "refused", "freed"]);
        let calls = &outcome.exchanges[&gpu::CMD_GPU_GET_ID];
        // The device number came from the recorded parameters: the second GPU answers.
        assert_eq!(
            calls[0].ours,
            Ours::Answer {
                status: 0,
                output: GPU_ID.to_le_bytes().to_vec()
            }
        );
        // Freed with its device.
        assert!(matches!(calls[1].ours, Ours::NotSent(_)));
        let caps = &outcome.exchanges[&0x80_1401];
        let Ours::Answer { status: 0, output } = &caps[0].ours else {
            panic!("{:?}", caps[0].ours);
        };
        // The parameters, then the table; the bytes behind the three of the table stay.
        assert_eq!(output.len(), 21);
        assert_eq!(output[..16], caps[0].input[..16]);
        assert_eq!(output[19..], [0, 0x11]);
        assert_ne!(output[16..19], [0; 3]);
        let mut same = caps[0].clone();
        same.output = output.clone();
        assert_eq!(judge(0x80_1401, &same, None).0, Verdict::D);
        assert_eq!(judge(0x80_1401, &caps[1], None).0, Verdict::B);
        let text = report(&outcome, &command_names());
        assert!(text.contains("\ncaps: B 00801401"), "{text}");
        assert!(text.contains("nothing differs: made up question"), "{text}");
    });
}

/// Temporary: the recorder with a made-up driver, and the replay of what it wrote.
#[test]
fn parity_replay_recorder() {
    let source = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/src/rmapi/parity_rec/test-rec.sh"
    );
    let folder = std::env::temp_dir().join(format!("parity-rec-{}", std::process::id()));
    let run = std::process::Command::new("sh")
        .arg(source)
        .arg(&folder)
        .output()
        .unwrap();
    std::println!("{}", String::from_utf8_lossy(&run.stdout));
    std::println!("{}", String::from_utf8_lossy(&run.stderr));
    assert!(run.status.success());
    let files = recordings(&folder.join("rec"));
    assert_eq!(files.len(), 3);
    with_large_stack(move || {
        let mut outcome = Outcome::default();
        for (name, path) in files {
            let recording = parse(&name, &std::fs::read_to_string(path).unwrap());
            assert_eq!(recording.unreadable, 0);
            replay(recording, &Board::default(), false, &mut outcome);
        }
        panic!("{}", report(&outcome, &command_names()));
    });
}
