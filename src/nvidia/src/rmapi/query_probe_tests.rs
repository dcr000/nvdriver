//! Sends the queries of `p100_query_table.inc` and `p100_query_table_closed.inc` to this node with a Tesla P100 PCIe
//! 16 GB, and prints one line for each, in the form of `p100-query.c`, which sends the same tables to NVIDIA's driver
//! (the second one when it is built with `-DCLOSED`). `diff` compares the two.
//!
//! * `NV_RS_QUERY_OUT`: the lines go to `<this>.txt` and `<this>-closed.txt`. Without it they go to stderr, each with
//!   "QP " before it.
//! * `NV_RS_P100_PROM`: the bytes of the PROM window (BAR0 from 0x300000), or the VBIOS image, read at run time.
//! * `NV_RS_P100_REGS`: lines `<offset hex> <value hex>` with BAR0 words, read at run time.
//!
//! Without the two files the card has the values that the tests of this directory hold for a P100, and no VBIOS.
use super::channel_tests::RecordingEngine;
use super::client::UserWrites;
use super::control_table::METHODS;
use super::escape;
use super::gpu::{self, GpuFacts, GrFloorsweeping, PciBars};
use super::memory::VideoRegion;
use super::node::{self, Call, ControlNode, Step};
use super::nvml_ctrl;
use super::replay_tests::CaptureOs;
use super::server::Caller;
use super::system::Gpu;
use crate::gpu::pascal_sm_order::PesMasks;
use nv_rs_abi::{CardInfo, PciInfo};
extern crate std;
use std::{
    boxed::Box,
    cell::RefCell,
    collections::{BTreeMap, BTreeSet},
    format,
    io::Write,
    string::{String, ToString},
    vec::Vec,
};

type Node = ControlNode<16, 1024>;

/// Each table with what the name of its file of lines has at the end.
const TABLES: [(&str, &str); 2] = [
    (include_str!("p100_query_table.inc"), ""),
    (include_str!("p100_query_table_closed.inc"), "-closed"),
];
const GP100: u32 = 0x1300_00a1;
const P100_PCI: u32 = 0x15f8_10de;
const VRAM_BYTES: u64 = 16 << 30;
/// Bus 1, slot 0: made up.
const GPU_ID: u32 = 0x100;
const DEVICE: u32 = 0xaaaa_0080;
const SUBDEVICE: u32 = 0xaaaa_2080;
/// The user address in the requests that have one. Nothing is read there: the buffer is passed beside it.
const USER_ADDRESS: u32 = 0x10_0000;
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

fn word(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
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
/// A number of the table: decimal, or hexadecimal with 0x.
fn number(text: &str) -> u32 {
    match text.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16).unwrap(),
        None => text.parse().unwrap(),
    }
}

// ---- The table ----

#[derive(Clone, Default)]
struct Query {
    cmd: u32,
    name: &'static str,
    /// The input as text, with the value of this request in place of a list.
    input: String,
    params: Vec<u8>,
    /// The words that hold the id of the card, and the address and length of the buffer.
    gpu_id_at: Vec<usize>,
    buffer: Option<(usize, usize)>,
}

/// The values of a list such as "1,4..6".
fn values(text: &str) -> Vec<u32> {
    let mut all = Vec::new();
    for part in text.split(',') {
        match part.split_once("..") {
            Some((first, last)) => all.extend(number(first)..=number(last)),
            None => all.push(number(part)),
        }
    }
    all
}

fn queries(table: &'static str) -> Vec<Query> {
    let mut all = Vec::new();
    for line in table.lines() {
        let Some(fields) = line.strip_prefix("Q(").and_then(|l| l.strip_suffix(')')) else {
            continue;
        };
        let mut fields = fields.splitn(4, ", ");
        let mut field = || fields.next().unwrap().trim_matches('"');
        let (cmd, size, name, input) = (number(field()), number(field()), field(), field());
        let mut open = std::vec![Query {
            cmd,
            name,
            params: std::vec![0; size as usize],
            ..Query::default()
        }];
        for token in input.split_whitespace() {
            let (offset, value) = token.split_once('=').unwrap();
            let at = number(offset) as usize;
            open = open
                .into_iter()
                .flat_map(|query| {
                    let one = |text: String, word: u32| {
                        let mut query = query.clone();
                        if !query.input.is_empty() {
                            query.input.push(' ');
                        }
                        query.input.push_str(&format!("{offset}={text}"));
                        put(&mut query.params, at, word);
                        query
                    };
                    if value == "GPU" {
                        let mut query = one(value.to_string(), GPU_ID);
                        query.gpu_id_at.push(at);
                        std::vec![query]
                    } else if let Some(len) = value.strip_prefix('@') {
                        let mut query = one(value.to_string(), USER_ADDRESS);
                        query.buffer = Some((at, number(len) as usize));
                        std::vec![query]
                    } else {
                        let all = values(value);
                        all.iter().map(|&v| one(format!("{v:#x}"), v)).collect()
                    }
                })
                .collect();
        }
        all.extend(open);
    }
    all
}

/// The words as text; the zeros at the end only as a number.
fn show(words: &[u32], text: impl Fn(usize, u32) -> Option<&'static str>) -> String {
    let shown = |at: usize| text(at, words[at]).map_or(format!("{:x}", words[at]), String::from);
    let used = (0..words.len())
        .rev()
        .find(|&at| words[at] != 0 || text(at, 0).is_some())
        .map_or(0, |last| last + 1);
    let mut out: String = (0..used).map(|at| format!(" {}", shown(at))).collect();
    if used < words.len() {
        out.push_str(&format!(" +{}", words.len() - used));
    }
    out
}

impl Query {
    fn answer_text(&self, answer: &Answer) -> String {
        let mut line = format!("{:08x} {} [{}]", self.cmd, self.name, self.input);
        let (status, params, buffer) = match answer {
            Answer::Panicked => return line + " panicked",
            Answer::Errno(errno) => return line + &format!(" errno {errno}"),
            Answer::Reply {
                status,
                params,
                buffer,
            } => (*status, params, buffer),
        };
        line.push_str(&format!(" status {status:x}"));
        // The reply of a refused request says nothing, unless something was written.
        if status != 0 && *params == self.params && buffer.iter().all(|byte| *byte == 0) {
            return line;
        }
        line.push(':');
        line.push_str(&show(&words(params), |at, word| {
            if self
                .buffer
                .is_some_and(|(b, _)| at == b / 4 || at == b / 4 + 1)
            {
                Some("ptr")
            } else if self.gpu_id_at.contains(&(4 * at)) && word == GPU_ID {
                Some("GPU")
            } else {
                None
            }
        }));
        if self.buffer.is_some() {
            line.push_str(" |");
            line.push_str(&show(&words(buffer), |_, _| None));
        }
        line
    }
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
    // The BAR sizes that `lspci` shows for this model; the addresses are made up. HBM2 with ECC on is its default.
    facts.bars = Some(PciBars {
        bar0: 0xf600_0000,
        bar0_size: 0x100_0000,
        bar1: 0x38_0000_0000,
        bar1_size: 16 << 30,
        bar2: 0x3c_0000_0000,
        bar2_size: 0x200_0000,
    });
    facts.ecc_enabled = true;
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

// ---- The requests ----

enum Answer {
    Reply {
        status: u32,
        params: Vec<u8>,
        buffer: Vec<u8>,
    },
    /// The ioctl itself failed.
    Errno(u32),
    Panicked,
}

struct Machine {
    node: Box<Node>,
    os: CaptureOs,
    engine: RecordingEngine,
    client: u32,
}

impl Machine {
    /// A P100, and a program without root rights that has a client, a device and a subdevice.
    fn new(board: &Board) -> Self {
        let mut machine = Self {
            node: p100_node(&[GPU_ID], board),
            os: CaptureOs::default(),
            engine: RecordingEngine::default(),
            client: 0,
        };
        let mut top = [0u8; 0x30];
        let result = machine.run(escape::RM_ALLOC, &mut top, &mut Vec::new(), &mut []);
        assert_eq!((result, word(&top, 40)), (Some(0), 0));
        machine.client = word(&top, 8);
        let client = machine.client;
        machine.alloc(
            client,
            DEVICE,
            gpu::CLASS_DEVICE,
            &[(0, 0), (4, client), (48, 2)],
        );
        machine.alloc(DEVICE, SUBDEVICE, gpu::CLASS_SUBDEVICE, &[]);
        machine
    }
    /// One ioctl; `None` when the code under test panicked.
    fn run(
        &mut self,
        escape: u32,
        top: &mut [u8],
        params: &mut Vec<u8>,
        nested: &mut [u8],
    ) -> Option<i32> {
        let call = Call {
            caller: Caller {
                owner: 1,
                pid: 0,
                admin: false,
                gpu_access: 0xff,
                pinned: false,
            },
            escape,
            control_node: true,
        };
        let (node, os, engine) = (&mut self.node, &mut self.os, &mut self.engine);
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut writes = UserWrites::default();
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
        .ok()
    }
    fn alloc(&mut self, parent: u32, handle: u32, class: u32, fields: &[(usize, u32)]) {
        let len = super::abi::parameter_size(class, true).map_or(0, |len| len as usize);
        let mut params = std::vec![0u8; len];
        for &(offset, value) in fields {
            put(&mut params, offset, value);
        }
        let mut top = [0u8; 0x30];
        put(&mut top, 0, self.client);
        put(&mut top, 4, parent);
        put(&mut top, 8, handle);
        put(&mut top, 12, class);
        put(&mut top, 16, if len == 0 { 0 } else { 0x1000 });
        let result = self.run(escape::RM_ALLOC, &mut top, &mut params, &mut []);
        assert_eq!((result, word(&top, 40)), (Some(0), 0), "class {class:#x}");
    }
    fn control(&mut self, cmd: u32, sent: &[u8], buffer: usize) -> Answer {
        let mut params = sent.to_vec();
        let mut top = [0u8; 0x20];
        put(&mut top, 0, self.client);
        let object = match cmd >> 16 {
            0 => self.client,
            0x80 => DEVICE,
            _ => SUBDEVICE,
        };
        put(&mut top, 4, object);
        put(&mut top, 8, cmd);
        put(&mut top, 16, if sent.is_empty() { 0 } else { 0x1000 });
        put(&mut top, 24, sent.len() as u32);
        let nested = Node::nested_plan(&top, &params).map_or(0, |plan| plan.len);
        let mut nested = std::vec![0u8; nested];
        let result = self.run(escape::RM_CONTROL, &mut top, &mut params, &mut nested);
        nested.resize(buffer, 0);
        match result {
            None => Answer::Panicked,
            Some(0) => Answer::Reply {
                status: word(&top, 28),
                params: if Node::params_copy_out(escape::RM_CONTROL, &top) {
                    params.truncate(sent.len());
                    params
                } else {
                    sent.to_vec()
                },
                buffer: nested,
            },
            Some(errno) => Answer::Errno(errno.unsigned_abs()),
        }
    }
}

/// The lines go past libtest's capture, so that a passing run shows them too.
fn write_lines(lines: &[String], suffix: &str) {
    if let Ok(path) = std::env::var("NV_RS_QUERY_OUT") {
        let file = format!("{path}{suffix}.txt");
        std::fs::write(file, lines.join("\n") + "\n").unwrap();
        return;
    }
    note(lines);
}
fn note(lines: &[String]) {
    let text: String = lines.iter().map(|line| format!("QP {line}\n")).collect();
    std::io::stderr().lock().write_all(text.as_bytes()).unwrap();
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

#[test]
fn p100_query_probe_answers() {
    with_large_stack(|| {
        let board = Board::from_environment();
        let mut machine = Machine::new(&board);
        // What a start asks for is not what a query asks for.
        let start = std::mem::take(&mut *board.missing.borrow_mut());
        let mut needs: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
        for (table, suffix) in TABLES {
            let mut lines = Vec::new();
            for query in queries(table) {
                let buffer = query.buffer.map_or(0, |(_, len)| len);
                let answer = machine.control(query.cmd, &query.params, buffer);
                lines.push(query.answer_text(&answer));
                let missing = std::mem::take(&mut *board.missing.borrow_mut());
                if !missing.is_empty() {
                    needs.entry(query.cmd).or_default().extend(missing);
                }
            }
            write_lines(&lines, suffix);
        }
        // The registers that the start or an answer asked for and that `NV_RS_P100_REGS` does not have.
        let mut lines = std::vec![format!("NEEDS start {start:x?}")];
        lines.extend(
            needs
                .iter()
                .map(|(cmd, offsets)| format!("NEEDS {cmd:08x} {offsets:x?}")),
        );
        note(&lines);
    });
}

/// Which controls of the three classes this node answers for a P100 when their parameters are zeros: one line each
/// with the flags, the size and the status. A control with a needed input shows an error here.
#[test]
fn p100_query_probe_methods() {
    with_large_stack(|| {
        let board = Board::default();
        let mut machine = Machine::new(&board);
        let mut lines = Vec::new();
        for method in METHODS
            .iter()
            .filter(|m| [0, 0x80, 0x2080].contains(&(m.id >> 16)))
        {
            let zeros = std::vec![0u8; method.param_size as usize];
            let answer = match machine.control(method.id, &zeros, 0) {
                Answer::Reply { status, params, .. } => {
                    let written = params.iter().any(|byte| *byte != 0);
                    format!("{status:x}{}", if written { " written" } else { "" })
                }
                Answer::Errno(errno) => format!("errno {errno}"),
                Answer::Panicked => "panicked".into(),
            };
            if answer == "panicked" {
                machine = Machine::new(&board);
            }
            lines.push(format!(
                "METHOD {:08x} {:06x} {} {answer}",
                method.id, method.flags, method.param_size
            ));
        }
        note(&lines);
    });
}

/// The four controls that give the graphics engine's list, asked for each index of it.
#[test]
fn p100_query_probe_gr_lists() {
    with_large_stack(|| {
        let board = Board::default();
        let mut machine = Machine::new(&board);
        let mut lines = Vec::new();
        for index in 0..super::abi::gr_info_max_size() as u32 {
            // The pointer lists: count, address of the list. The others: count, list.
            let mut asked = Vec::new();
            for (cmd, size) in [(0x2080_1201u32, 32usize), (0x80_1104, 16)] {
                let mut params = std::vec![0u8; size];
                put(&mut params, 0, 1);
                put(&mut params, 8, USER_ADDRESS);
                asked.push(match machine.pointer_list(cmd, &params, index) {
                    Ok(value) => format!("{value:x}"),
                    Err(status) => format!("status {status:x}"),
                });
            }
            for cmd in [0x80_1110u32, 0x2080_1228] {
                let mut params = std::vec![0u8; 488];
                put(&mut params, 0, 1);
                put(&mut params, 4, index);
                asked.push(match machine.control(cmd, &params, 0) {
                    Answer::Reply {
                        status: 0, params, ..
                    } => format!("{:x}", word(&params, 8)),
                    Answer::Reply { status, .. } => format!("status {status:x}"),
                    _ => "failed".into(),
                });
            }
            lines.push(format!("GRINFO {index:02x} {}", asked.join(" / ")));
        }
        note(&lines);
    });
}

impl Machine {
    /// The value of one index of a list behind a pointer.
    fn pointer_list(&mut self, cmd: u32, params: &[u8], index: u32) -> Result<u32, u32> {
        let mut params = params.to_vec();
        let mut top = [0u8; 0x20];
        put(&mut top, 0, self.client);
        let device = cmd >> 16 == 0x80;
        put(&mut top, 4, if device { DEVICE } else { SUBDEVICE });
        put(&mut top, 8, cmd);
        put(&mut top, 16, 0x1000);
        put(&mut top, 24, params.len() as u32);
        let mut nested = [0u8; 8];
        put(&mut nested, 0, index);
        match self.run(escape::RM_CONTROL, &mut top, &mut params, &mut nested) {
            Some(0) if word(&top, 28) == 0 => Ok(word(&nested, 4)),
            Some(0) => Err(word(&top, 28)),
            _ => Err(u32::MAX),
        }
    }
}
