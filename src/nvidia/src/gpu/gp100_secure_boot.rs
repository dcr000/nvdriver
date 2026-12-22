//! Starts FECS and GPCCS on a GP100 with signed firmware, and takes everything back.
//!
//! The firmware is linux-firmware's `nvidia/gp100`, or that of driver 580.178.04. The sequence is the
//! same up to the ACR; with the 580 images [`pmu_start`] follows it.
//!
//! It is Linux v6.8 Nouveau's for this chip (`nv130_chipset`: `gm200_acr` on
//! `gm200_pmu`, no SEC2): reset GR and PFIFO, set PGRAPH up, let the high-secure ACR on the PMU
//! protect the region ([`gp100_wpr`](super::gp100_wpr)) and load both falcons out of it, then
//! start them. [`stop`] puts GR in reset, runs the ACR's unload image, which releases the region,
//! and restores the registers. NVIDIA's driver binds to the card again after that; it cannot while
//! a region is still protected.
use super::{
    acr_wpr_region::INDEXED_REGISTER as WPR_INFO,
    bar0_poll::is_pri_fault_word,
    gp100_acr::{AcrFirmware, BOOT_DESCRIPTOR_WORDS},
    gp100_wpr::REGION_BYTES,
    gp106_upload::Bus,
    gr_golden::{FECS_MAILBOX0, FECS_METHOD_DATA, FECS_METHOD_PUSH},
    legacy_hal::pre_gsp_boot::{
        FECS_METHOD_DISCOVER_IMAGE_SIZE, FECS_METHOD_DISCOVER_PM_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_ZCULL_IMAGE_SIZE,
    },
    pmu_level::PRAMIN,
    registers::RegisterIo,
};
use crate::{
    fifo::load::BAR1_USERD_BASE,
    le::idx,
    mmu::{
        bar1_setup::{BAR1_BLOCK, BAR1_BLOCK_ENABLE},
        pramin::{self, Window},
        v2_map::encode_v2_pte,
    },
    rmapi::status::TIMEOUT,
};
use nv_rs_abi::NvStatus;

#[path = "gp100_pmu_start.rs"]
mod pmu_start;
pub use pmu_start::{boot_vector, PmuFirmware};

const PMC_ENABLE: u32 = 0x200;
const PMC_ENABLE_FIFO: u32 = 1 << 8;
/// Nouveau `gk104_mc_reset`: the PMU is bit 13.
const PMC_ENABLE_PMU: u32 = 1 << 13;
const PRAMIN_WINDOW: u32 = 0x1700;
const PTOP_DEVICE_INFO: u32 = 0x2_2700;
/// One register for each runlist, 8 bytes apart: entries in 15:0, update pending in bit 20.
const RUNLIST_STATUS: u32 = 0x2284;
const RUNLIST_BUSY: u32 = 0x0010_ffff;
const BAR1_USERD_ENABLE: u32 = 1 << 28;
const FB_MMU_CTRL: u32 = 0x10_0c80;
const FB_MMU_BUFFER_SIZE: u32 = 0x10_0cc4;
const FB_MMU_WRITE: u32 = 0x10_0cc8;
const FB_MMU_READ: u32 = 0x10_0ccc;
const PMU: u32 = 0x10_a000;
const FECS: u32 = 0x40_9000;
const GPCCS: u32 = 0x41_a000;
/// Falcon registers, relative to the falcon's base.
const MAILBOX0: u32 = 0x040;
const CPUCTL: u32 = 0x100;
const DMACTL: u32 = 0x10c;

/// Bring-up notes. The codes are those of the first code that started a Tesla P100 this way, so
/// that logs stay comparable.
pub mod note {
    /// 1 once the PMU took the instance block and the unload bootloader, before anything is
    /// protected.
    pub const PMU_PROOF: u32 = 0x4c47_0031;
    /// PMU mailbox 0 after each ACR run; 0 is success.
    pub const ACR_MAILBOX: u32 = 0x4c47_0033;
    /// FECS mailbox 0 once both falcons are ready.
    pub const FECS_READY: u32 = 0x4c47_0046;
    /// FECS mailbox 0, FECS and GPCCS CPUCTL when they do not get ready.
    pub const FECS_TIMEOUT: u32 = 0x4c47_0047;
    /// Status of the runlist that made the start refuse the card as busy.
    pub const BUSY_RUNLIST: u32 = 0x4c47_0061;
    /// Context sizes: main image, zcull, PM.
    pub const CONTEXT_SIZES: u32 = 0x4c47_004a;
    /// `NV_PMC_ENABLE` after every engine was enabled.
    pub const PMC_ENABLED: u32 = 0x4c47_0152;
    /// 1 when the PMU wants debug signatures.
    pub const PMU_DEBUG: u32 = 0x4c47_0300;
    /// ACR load: 1 PMU reset, 2 instance bound, 3 bootloader staged, 4 ACR halted with mailbox 0,
    /// 5 region 1 is the one asked for. With the PMU's firmware also: 6 the PMU is halted in
    /// light-secure mode, 7 bound, 8 arguments written, 9 firmware started, 10 its first message
    /// taken, then the requests: 11 region, 12 FECS, 13 GPCCS.
    pub const LOAD_STAGE: u32 = 0x4c47_0310;
    /// Region asked for, then region 1 as read back: start and end, start and limit, >> 16.
    pub const WPR_REQUESTED: u32 = 0x4c47_0313;
    pub const WPR_READ: u32 = 0x4c47_0315;
    /// Result of each try of the unload, or of the PMU reset alone when only that is repeated: 0 or
    /// an errno. There is a second one only after a failure.
    pub const UNLOAD_RESULT: u32 = 0x4c47_0317;
    pub const FALCONS_STARTED: u32 = 0x4c47_0318;
    /// 0x320..=0x32d, see [`readouts`](super::readouts).
    pub const READOUTS: u32 = 0x4c47_0320;
    /// The [`Stage`](super::Stage) about to run; on a failure the stage, then the errno.
    pub const STAGE: u32 = 0x4c47_0330;
    pub const FAILED_STAGE: u32 = 0x4c47_0331;
    pub const FAILED_ERROR: u32 = 0x4c47_0332;
    /// Regions 1 and 2 >> 16: start and limit before the load, then after the unload.
    pub const WPR_BEFORE_AFTER: u32 = 0x4c47_0344;
    /// Steps of [`stop`](super::stop) that failed, 0 for none: bit 0 GR and PFIFO reset, 1 MMU
    /// buffers, 2 PMU reset or ACR unload, 3 a region is still protected, 4 `NV_PMC_ENABLE`,
    /// 5 the reset that stops the PMU's firmware, 6 a voltage register changed.
    pub const STOP_FAILURES: u32 = 0x4c47_0350;

    // The start of the PMU's firmware.
    /// The voltage words before the ACR runs: four of the PWM regulator, seven GPIO lines.
    pub const VOLTAGE_BEFORE: u32 = 0x4c47_0367;
    /// PMU SCTL and CPUCTL after the ACR.
    pub const PMU_SCTL: u32 = 0x4c47_036b;
    pub const PMU_CPUCTL: u32 = 0x4c47_036c;
    /// Bit 0 the instance block was bound again, bit 1 the transfer indices were written again.
    pub const PMU_BIND_REPAIRED: u32 = 0x4c47_036e;
    pub const PMU_BOOT_VECTOR: u32 = 0x4c47_0370;
    /// The PMU's clock in kHz.
    pub const PMU_CLOCK: u32 = 0x4c47_0371;
    /// Words of the argument block that read back wrong; all ones when none can be read.
    pub const PMU_ARGUMENTS_WRONG: u32 = 0x4c47_0373;
    /// PMU CPUCTL, mailboxes 0 and 1 and IRQSTAT two seconds after the start.
    pub const PMU_RUNNING: u32 = 0x4c47_0374;
    /// From the first message.
    pub const PMU_FALCON_VALUE: u32 = 0x4c47_0377;
    /// Milliseconds until the first message.
    pub const PMU_ANSWER_MS: u32 = 0x4c47_037a;
    /// Comparisons of the voltage words in the two seconds after the start.
    pub const VOLTAGE_CHECKS: u32 = 0x4c47_037b;
    /// The voltage words when they differ from the first ones, all ones from the first that does not
    /// read on, then the errno of the PMU reset.
    pub const VOLTAGE_CHANGED: u32 = 0x4c47_037c;
    /// Status of the first message and of each request; bit 16 for an error on the driver's side.
    pub const PMU_FIRST_MESSAGE: u32 = 0x4c47_0381;
    pub const REGION_REQUEST: u32 = 0x4c47_0382;
    pub const BOOTSTRAP_REQUEST: u32 = 0x4c47_0383;
    /// SCTL of FECS and GPCCS after the requests.
    pub const GRAPHICS_SCTL: u32 = 0x4c47_0384;
    /// Type of an unexpected event message.
    pub const PMU_EVENT: u32 = 0x4c47_0385;
    /// After the last request or the first failure: irregular messages, refused messages.
    pub const PMU_MESSAGES: u32 = 0x4c47_0386;
    /// PMU IRQSTAT at the same time.
    pub const PMU_INTERRUPTS: u32 = 0x4c47_0387;
}

/// The steps of [`start`] as `note::STAGE` reports them. `Check` comes first; the gaps are steps of
/// the older code that this one does not have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Stage {
    Memory = 0,
    PmuProof = 1,
    Reset = 2,
    Enable = 3,
    MmuBuffers = 5,
    GraphicsInit = 8,
    AcrLoad = 9,
    Falcons = 10,
    Check = 11,
    PmuFirmware = 12,
    Requests = 13,
}

/// Register access with time and notes. `monotonic_ns` must advance across `tick`.
pub trait Host: RegisterIo {
    fn delay_us(&mut self, microseconds: u32);
    fn monotonic_ns(&mut self) -> u64;
    /// Gives the CPU away until the next scheduler tick.
    fn tick(&mut self);
    fn note(&mut self, code: u32, value: u32);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Register(NvStatus),
    /// A register that must read answered with a privilege error, or did not keep its value.
    Fault,
    /// Video memory did not keep what was written.
    Memory,
    Timeout,
    /// A region was protected before the start, or stays protected after the unload.
    Protected,
    /// PFIFO is in use: a runlist has entries, or BAR1 or its USERD window is bound.
    Busy,
    /// The PMU is off, or the device table names no graphics engine.
    Absent,
    /// The firmware images do not fit the falcon.
    Firmware,
    /// ACR mailbox 0 `0x10`: this board accepts none of the signatures.
    Refused,
    /// Any other nonzero ACR mailbox 0.
    Acr(u32),
    /// The PMU's firmware is not in the expected state, or answered something unexpected.
    PmuFirmware,
    /// A voltage register changed while the PMU's firmware ran. The PMU was stopped.
    Voltage,
}

impl From<NvStatus> for Error {
    fn from(status: NvStatus) -> Self {
        if status == TIMEOUT {
            Self::Timeout
        } else {
            Self::Register(status)
        }
    }
}

impl Error {
    pub const fn errno(self) -> i32 {
        match self {
            Self::Timeout => -110,
            Self::Protected | Self::Busy => -16,
            Self::Absent => -19,
            Self::Firmware => -22,
            Self::PmuFirmware => -71,
            Self::Register(_)
            | Self::Fault
            | Self::Memory
            | Self::Refused
            | Self::Acr(_)
            | Self::Voltage => -5,
        }
    }
}

const PAGE: u64 = 0x1000;
/// Room for the larger ACR image, and where the PMU sees it.
pub const CODE_BYTES: usize = 0x1_0000;
const CODE_VA: u64 = 0x1_0000;
/// The instance block, one page for each of the four directory levels, and the page table.
const TABLE_BYTES: usize = 6 * PAGE as usize;
/// Two more page tables map the surface of the PMU's firmware.
const PMU_TABLE_BYTES: usize = TABLE_BYTES + 2 * PAGE as usize;
/// What one page table maps.
const TABLE_SPAN: u64 = 512 * PAGE;
/// Size of the 580 region: the PMU's firmware is in it as well.
const PMU_REGION_BYTES: u32 = 0x10_0000;
const MMU_BUFFER_BYTES: u64 = 0x2_0000;
/// Below this the top guard of [`legacy_vram_window`](crate::mmu::vram::legacy_vram_window) is
/// smaller than 48 MiB.
const MIN_VRAM: u64 = 512 << 20;
/// Distance of the region from the end of video memory.
const BELOW_TOP: u64 = 32 << 20;

/// Video memory of one start: the region, the ACR's code, its instance block and page tables, and
/// the MMU's two debug buffers. With the PMU's firmware there are also an unprotected copy of the
/// region below it and the firmware's surface behind the rest. All of it lies in the top 48 MiB,
/// which the legacy runtime leaves out of its allocator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    wpr: u64,
    pmu_firmware: bool,
}

impl Layout {
    /// `None` when `vram_bytes` is too small.
    pub fn new(vram_bytes: u64) -> Option<Self> {
        if vram_bytes < MIN_VRAM {
            return None;
        }
        let below = vram_bytes - BELOW_TOP;
        Some(Self {
            wpr: below - below % u64::from(REGION_BYTES),
            pmu_firmware: false,
        })
    }

    /// The layout for the images of driver 580.178.04.
    pub fn with_pmu_firmware(vram_bytes: u64) -> Option<Self> {
        let shadow = Self::new(vram_bytes)?.wpr;
        Some(Self {
            wpr: shadow + u64::from(PMU_REGION_BYTES),
            pmu_firmware: true,
        })
    }

    pub fn region_bytes(self) -> u32 {
        if self.pmu_firmware {
            PMU_REGION_BYTES
        } else {
            REGION_BYTES
        }
    }

    /// The unprotected copy of the 580 region.
    pub fn shadow(self) -> Option<u64> {
        let size = u64::from(self.region_bytes());
        self.pmu_firmware.then(|| self.wpr - size)
    }

    pub fn table_bytes(self) -> usize {
        if self.pmu_firmware {
            PMU_TABLE_BYTES
        } else {
            TABLE_BYTES
        }
    }

    pub fn wpr(self) -> u64 {
        self.wpr
    }

    fn code(self) -> u64 {
        self.wpr + u64::from(self.region_bytes())
    }

    fn instance(self) -> u64 {
        self.code() + CODE_BYTES as u64
    }

    fn mmu_write(self) -> u64 {
        self.instance() + 0x1_0000
    }

    fn mmu_read(self) -> u64 {
        self.mmu_write() + MMU_BUFFER_BYTES
    }

    fn surface(self) -> u64 {
        self.mmu_read() + MMU_BUFFER_BYTES
    }

    /// The instance block and tables that map `CODE_BYTES` of code at `CODE_VA`, in the word layout
    /// Nouveau's PMU instance has on this chip. `legacy_hal`'s `encode_inst_pdb` also turns
    /// replayable faults on, which the ACR's address space must not have.
    pub fn page_tables(self, output: &mut [u8]) -> Result<(), Error> {
        if output.len() != self.table_bytes() {
            return Err(Error::Firmware);
        }
        idx::zero(output);
        let page = |index: u64| self.instance() + index * PAGE;
        idx::put_u64(output, 0x200, page(1) | 1 << 10 | 1 << 11);
        idx::put_u64(output, 0x208, (1 << 49) - 1);
        // Every directory entry of a low address is the first one; the last level has pairs, and the
        // second half of a pair names the 4 KiB table.
        for level in 1..=4 {
            let entry = level as usize * PAGE as usize + if level == 4 { 8 } else { 0 };
            idx::put_u64(output, entry, page(level + 1) >> 4 | 2);
        }
        for index in 0..CODE_BYTES as u64 / PAGE {
            let entry = 5 * PAGE + (CODE_VA / PAGE + index) * 8;
            let address = self.code() + index * PAGE;
            idx::put_u64(
                output,
                entry as usize,
                encode_v2_pte(address, 0, 0, false, false),
            );
        }
        if self.pmu_firmware {
            self.map_surface(output);
        }
        Ok(())
    }

    fn map_surface(self, output: &mut [u8]) {
        let first = pmu_start::SURFACE_VA / TABLE_SPAN;
        for table in 0..pmu_start::SURFACE_BYTES.div_ceil(TABLE_SPAN) {
            let entry = 4 * PAGE + (first + table) * 16 + 8;
            let next = self.instance() + (6 + table) * PAGE;
            idx::put_u64(output, entry as usize, next >> 4 | 2);
        }
        for index in 0..pmu_start::SURFACE_BYTES / PAGE {
            let address = self.surface() + index * PAGE;
            idx::put_u64(
                output,
                (6 * PAGE + index * 8) as usize,
                encode_v2_pte(address, 0, 0, false, false),
            );
        }
    }
}

/// What [`start`] writes and runs.
pub struct Images<'a> {
    pub region: &'a [u8],
    pub tables: &'a [u8],
    pub load: &'a [u8],
    pub load_firmware: &'a AcrFirmware<'a>,
    pub unload: Unload<'a>,
}

/// What [`stop`] writes and runs. Kept from the start on, so that a teardown allocates nothing.
#[derive(Clone, Copy)]
pub struct Unload<'a> {
    pub image: &'a [u8],
    pub firmware: &'a AcrFirmware<'a>,
}

/// What has to be undone. All-zero is "nothing".
#[derive(Clone, Copy, Debug, Default)]
pub struct Session {
    layout: Layout,
    regions: [(u64, u64); 2],
    pmc_enable: u32,
    /// `NV_PMC_ENABLE` bits of GR and PFIFO once they were cycled.
    reset_mask: u32,
    /// `FB_MMU_CTRL`, `FB_MMU_BUFFER_SIZE`, `FB_MMU_WRITE` and `FB_MMU_READ`.
    mmu: [u32; 4],
    mmu_changed: bool,
    pmu_used: bool,
    acr_ran: bool,
    /// The PMU's firmware was started and not stopped since.
    pmu_runs: bool,
    /// `pmu_start::VOLTAGE` before the ACR ran, once `voltage_known`.
    voltage: pmu_start::Voltage,
    voltage_known: bool,
    protected: bool,
    distrusted: bool,
}

impl Session {
    /// Whether a region was protected, or could not be shown to be free, when [`start`] or [`stop`]
    /// last looked. NVIDIA's driver cannot start the card then. A power cut frees the region; whether
    /// less does is not known.
    pub fn still_protected(&self) -> bool {
        self.protected
    }

    /// Whether the PMU's firmware must not be started again before somebody has looked at the card: a
    /// voltage register changed, the firmware did not answer as expected, a step failed after it had
    /// started ([`stop_after_failure`] for the steps of the caller), or it could not be stopped. The next start would take a changed voltage for the normal
    /// one. No call takes this back.
    pub fn distrusted(&self) -> bool {
        self.distrusted
    }
}

/// Bytes of FECS's context images.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContextSizes {
    pub main: u32,
    pub zcull: u32,
    pub pm: u32,
}

fn read<H: Host>(host: &mut H, register: u32) -> Result<u32, Error> {
    let value = host.read32(register)?;
    if is_pri_fault_word(value) {
        return Err(Error::Fault);
    }
    Ok(value)
}

fn mask<H: Host>(host: &mut H, register: u32, mask: u32, value: u32) -> Result<(), Error> {
    let previous = read(host, register)?;
    Ok(host.write32(register, previous & !mask | value & mask)?)
}

/// As [`mask`], for a register whose value does not matter: whatever it reads as goes back.
fn touch<H: Host>(host: &mut H, register: u32, bits: u32) -> Result<(), Error> {
    let previous = host.read32(register)?;
    Ok(host.write32(register, previous | bits)?)
}

/// Up to 10 ms in steps of 10 us, for the states a falcon reaches at once.
fn settle<H: Host>(
    host: &mut H,
    mut ready: impl FnMut(&mut H) -> Result<bool, Error>,
) -> Result<(), Error> {
    for _ in 0..1000 {
        if ready(host)? {
            return Ok(());
        }
        host.delay_us(10);
    }
    Err(Error::Timeout)
}

/// Up to 2 s, for firmware to answer.
fn wait<H: Host>(
    host: &mut H,
    mut answer: impl FnMut(&mut H) -> Result<Option<u32>, Error>,
) -> Result<u32, Error> {
    let start = host.monotonic_ns();
    loop {
        if let Some(value) = answer(host)? {
            return Ok(value);
        }
        if host.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
            return Err(Error::Timeout);
        }
        host.tick();
    }
}

impl From<pramin::Error> for Error {
    fn from(error: pramin::Error) -> Self {
        match error {
            pramin::Error::Register(status) => Self::Register(status),
            pramin::Error::Address | pramin::Error::Busy => Self::Memory,
        }
    }
}

/// Lends the PRAMIN window out and puts it back.
fn windowed<H: Host>(
    host: &mut H,
    run: impl FnOnce(&mut H, &mut Window) -> Result<(), Error>,
) -> Result<(), Error> {
    let previous = host.read32(PRAMIN_WINDOW)?;
    // A zero window is the state `Window::new` stands for.
    host.write32(PRAMIN_WINDOW, 0)?;
    let result = run(host, &mut Window::new());
    host.write32(PRAMIN_WINDOW, previous)?;
    result
}

/// Writes `words` at `address` of video memory and compares what the memory holds then.
#[inline(never)]
fn store<H: Host>(
    host: &mut H,
    address: u64,
    words: impl Iterator<Item = u32> + Clone,
) -> Result<(), Error> {
    windowed(host, |host, window| {
        for check in [false, true] {
            let mut at = address;
            for word in words.clone() {
                window.set_base(&mut Bus(&mut *host), at & !0xffff)?;
                let register = PRAMIN + (at & 0xffff) as u32;
                if !check {
                    host.write32(register, word)?;
                } else if host.read32(register)? != word {
                    return Err(Error::Memory);
                }
                at += 4;
            }
        }
        Ok(())
    })
}

fn store_image<H: Host>(host: &mut H, address: u64, image: &[u8]) -> Result<(), Error> {
    let (words, rest) = image.as_chunks::<4>();
    if words.is_empty() || !rest.is_empty() {
        return Err(Error::Firmware);
    }
    store(host, address, words.iter().map(|word| idx::u32(word, 0)))
}

/// Start and limit of regions 1 and 2. The last 128 KiB of a region follow its limit.
/// `acr_wpr_region::read_region` hides the bounds of a released region, which [`stop`] compares.
#[inline(never)]
fn regions<H: Host>(host: &mut H) -> Result<[(u64, u64); 2], Error> {
    let index = host.read32(WPR_INFO)? & 0xf;
    let mut bound = |select| -> Result<u64, Error> {
        host.write32(WPR_INFO, select)?;
        Ok(u64::from(host.read32(WPR_INFO)? & 0xffff_ff00) << 8)
    };
    let bounds = (|| Ok([(bound(2)?, bound(3)?), (bound(4)?, bound(5)?)]))();
    host.write32(WPR_INFO, index)?;
    bounds
}

fn protects((start, limit): (u64, u64)) -> bool {
    limit >= start && (start, limit) != (0, 0)
}

/// How far a boot got: PMU CPUCTL, mailboxes 0 and 1 and SCTL; region 1 raw; the GPC config; FECS
/// CPUCTL and SCTL; GPCCS CPUCTL and SCTL; FECS mailbox 0; `NV_PMC_ENABLE`; PMU DMACTL.
#[inline(never)]
fn readouts<H: Host>(host: &mut H) {
    let index = host.read32(WPR_INFO).unwrap_or(0) & 0xf;
    for (code, &(select, register)) in (note::READOUTS..).zip(&[
        (0, PMU + CPUCTL),
        (0, PMU + MAILBOX0),
        (0, PMU + 0x044),
        (0, PMU + 0x240),
        (2, WPR_INFO),
        (3, WPR_INFO),
        (0, 0x40_9604),
        (0, FECS + CPUCTL),
        (0, FECS + 0x240),
        (0, GPCCS + CPUCTL),
        (0, GPCCS + 0x240),
        (0, FECS_MAILBOX0),
        (0, PMC_ENABLE),
        (0, PMU + DMACTL),
    ]) {
        if select != 0 {
            let _ = host.write32(WPR_INFO, select);
        }
        let value = host.read32(register).unwrap_or(u32::MAX);
        host.note(code, value);
    }
    let _ = host.write32(WPR_INFO, index);
}

/// What the device table says, as Nouveau's `nvkm/subdev/top/gk104.c` decodes it: the reset bit of
/// graphics (device type 0), 0 if there is none, and a bit for each runlist in use.
fn devices<H: Host>(host: &mut H) -> Result<(u32, u32), Error> {
    let (mut graphics, mut runlists) = (0, 0);
    let (mut reset, mut kind) = (0, None);
    for index in 0..64 {
        let entry = host.read32(PTOP_DEVICE_INFO + index * 4)?;
        match entry & 3 {
            0 => continue,
            2 => {
                if entry & 4 != 0 {
                    reset = 1 << (entry >> 9 & 31);
                }
                if entry & 0x10 != 0 {
                    runlists |= 1 << (entry >> 21 & 15);
                }
            }
            3 => kind = Some((entry & 0x7fff_fffc) >> 2),
            _ => {}
        }
        if entry >> 31 == 0 {
            if kind == Some(0) && graphics == 0 {
                graphics = reset;
            }
            (reset, kind) = (0, None);
        }
    }
    Ok((graphics, runlists))
}

/// Refuses a card whose PFIFO is in use; its reset would cut off whoever uses it.
#[inline(never)]
fn check_idle<H: Host>(host: &mut H) -> Result<(), Error> {
    if read(host, BAR1_BLOCK)? & BAR1_BLOCK_ENABLE != 0
        || read(host, BAR1_USERD_BASE)? & BAR1_USERD_ENABLE != 0
    {
        return Err(Error::Busy);
    }
    let (_, runlists) = devices(host)?;
    for id in (0..16).filter(|id| runlists >> id & 1 != 0) {
        let status = read(host, RUNLIST_STATUS + id * 8)?;
        if status & RUNLIST_BUSY != 0 {
            host.note(note::BUSY_RUNLIST, status);
            return Err(Error::Busy);
        }
    }
    Ok(())
}

/// `gm200_flcn_disable` and `gm200_flcn_enable` for this PMU, which has no engine reset of its own:
/// interrupts off, a cycle of its `NV_PMC_ENABLE` bit, memory scrubbing, the chip id. Signed code in
/// the PMU may hide its registers, so the cycle, which stops that code, waits for none of them.
#[inline(never)]
fn reset_pmu<H: Host>(host: &mut H) -> Result<(), Error> {
    if let Ok(value) = read(host, PMU + 0x048) {
        let _ = host.write32(PMU + 0x048, value & !3);
    }
    let _ = host.write32(PMU + 0x014, u32::MAX);
    mask(host, PMC_ENABLE, PMC_ENABLE_PMU, 0)?;
    if host.read32(PMC_ENABLE)? & PMC_ENABLE_PMU != 0 {
        return Err(Error::Fault);
    }
    mask(host, PMC_ENABLE, PMC_ENABLE_PMU, PMC_ENABLE_PMU)?;
    host.read32(PMC_ENABLE)?;
    touch(host, PMU + MAILBOX0, 0)?;
    settle(host, |host| Ok(host.read32(PMU + DMACTL)? & 6 == 0))?;
    let boot0 = host.read32(0)?;
    Ok(host.write32(PMU + 0x084, boot0)?)
}

/// `gm200_pmu_flcn_bind_stat`: this PMU shows its context state in debug register 0x30e, not at
/// 0x0dc as the GP102 PMU does.
fn wait_bind<H: Host>(host: &mut H, state: u32) -> Result<(), Error> {
    settle(host, |host| {
        host.write32(PMU + 0x200, 0x30e)?;
        Ok(host.read32(PMU + 0x20c)? >> 12 & 7 == state)
    })
}

/// The bind part of `gm200_flcn_fw_load` with `gm200_pmu_flcn_bind_inst`.
#[inline(never)]
fn bind_pmu<H: Host>(host: &mut H, instance: u64) -> Result<(), Error> {
    mask(host, PMU + 0x048, 1, 1)?;
    for (offset, value) in [(0xe00, 4), (0xe04, 0), (0xe08, 4), (0xe0c, 5), (0xe10, 6)] {
        host.write32(PMU + offset, value)?;
    }
    mask(host, PMU + 0x090, 1 << 16, 1 << 16)?;
    host.write32(PMU + 0x480, 1 << 30 | (instance >> 12) as u32)?;
    wait_bind(host, 5)?;
    // A write-only register of interrupts to clear.
    touch(host, PMU + 0x004, 8)?;
    mask(host, PMU + 0x058, 2, 2)?;
    wait_bind(host, 0)
}

/// `gm200_flcn_fw_load`: the bootloader to the end of the PMU's instruction memory, its descriptor
/// to the start of the data memory.
#[inline(never)]
fn load_bootloader<H: Host>(host: &mut H, firmware: &AcrFirmware<'_>) -> Result<(), Error> {
    let (blocks, rest) = firmware.bootloader.as_chunks::<256>();
    let capacity = (host.read32(PMU + 0x108)? & 0x1ff) << 8;
    let offset = capacity.checked_sub(firmware.bootloader.len() as u32);
    let Some(offset) = offset.filter(|_| !blocks.is_empty() && rest.is_empty()) else {
        return Err(Error::Firmware);
    };
    host.write32(PMU + 0x180, 1 << 24 | offset)?;
    for (tag, block) in (firmware.boot_address >> 8..).zip(blocks) {
        host.write32(PMU + 0x188, tag)?;
        for word in block.as_chunks::<4>().0 {
            host.write32(PMU + 0x184, idx::u32(word, 0))?;
        }
    }
    let mut descriptor = [0; BOOT_DESCRIPTOR_WORDS];
    firmware
        .boot_descriptor(CODE_VA, &mut descriptor)
        .map_err(|_| Error::Firmware)?;
    let words = || {
        let arguments = (0..firmware.boot_arguments).map(|_| 0);
        descriptor.iter().copied().chain(arguments)
    };
    host.write32(PMU + 0x1c0, 1 << 24)?;
    for word in words() {
        host.write32(PMU + 0x1c4, word)?;
    }
    host.write32(PMU + 0x1c0, 1 << 25)?;
    for word in words() {
        if host.read32(PMU + 0x1c4)? != word {
            return Err(Error::Fault);
        }
    }
    Ok(())
}

/// Runs the staged ACR until it halts.
#[inline(never)]
fn run_acr<H: Host>(host: &mut H, boot_address: u32) -> Result<(), Error> {
    host.write32(PMU + MAILBOX0, 0xcafe_beef)?;
    host.write32(PMU + 0x104, boot_address)?;
    host.write32(PMU + CPUCTL, 2)?;
    let mailbox = wait(host, |host| {
        let halted = host.read32(PMU + CPUCTL)? & 0x10 != 0;
        Ok(if halted {
            Some(host.read32(PMU + MAILBOX0)?)
        } else {
            None
        })
    })?;
    host.note(note::ACR_MAILBOX, mailbox);
    host.write32(PMU + 0x004, 0x10)?;
    match mailbox {
        0 => Ok(()),
        0x10 => Err(Error::Refused),
        other => Err(Error::Acr(other)),
    }
}

/// `nvkm_acr_load` with `gm200_acr_wpr_check`. Linux-firmware's ACR also copies FECS and GPCCS out
/// of the region.
#[inline(never)]
fn load_acr<H: Host>(
    host: &mut H,
    session: &mut Session,
    firmware: &AcrFirmware<'_>,
) -> Result<(), Error> {
    let start = session.layout.wpr();
    let end = start + u64::from(session.layout.region_bytes());
    host.note(note::WPR_REQUESTED, (start >> 16) as u32);
    host.note(note::WPR_REQUESTED + 1, (end >> 16) as u32);
    reset_pmu(host)?;
    host.note(note::LOAD_STAGE, 1);
    bind_pmu(host, session.layout.instance())?;
    host.note(note::LOAD_STAGE, 2);
    load_bootloader(host, firmware)?;
    host.note(note::LOAD_STAGE, 3);
    session.acr_ran = true;
    run_acr(host, firmware.boot_address)?;
    host.note(note::LOAD_STAGE, 4);
    let [(read_start, limit), _] = regions(host)?;
    host.note(note::WPR_READ, (read_start >> 16) as u32);
    host.note(note::WPR_READ + 1, (limit >> 16) as u32);
    if read_start != start || limit + 0x2_0000 != end {
        return Err(Error::Fault);
    }
    host.note(note::LOAD_STAGE, 5);
    Ok(())
}

/// `nvkm_falcon_v1_start`: a falcon in secure mode wants the second start register.
fn start_falcon<H: Host>(host: &mut H, base: u32) -> Result<(), Error> {
    let secure = host.read32(base + CPUCTL)? & 0x40 != 0;
    let register = if secure { 0x130 } else { CPUCTL };
    Ok(host.write32(base + register, 2)?)
}

/// `gf100_gr_init_ctxctl_ext`: starts GPCCS and FECS and asks FECS for the context sizes.
#[inline(never)]
fn start_graphics_falcons<H: Host>(host: &mut H) -> Result<ContextSizes, Error> {
    host.note(note::FALCONS_STARTED, 1);
    host.write32(FECS_MAILBOX0, 0)?;
    host.write32(GPCCS + DMACTL, 0)?;
    host.write32(FECS + DMACTL, 0)?;
    start_falcon(host, GPCCS)?;
    start_falcon(host, FECS)?;
    let ready = wait(host, |host| {
        let value = host.read32(FECS_MAILBOX0)?;
        Ok(Some(value).filter(|value| value & 1 != 0 && !is_pri_fault_word(*value)))
    });
    match ready {
        Ok(value) => host.note(note::FECS_READY, value),
        Err(error) => {
            for (code, register) in
                (note::FECS_TIMEOUT..).zip([FECS_MAILBOX0, FECS + CPUCTL, GPCCS + CPUCTL])
            {
                let value = host.read32(register).unwrap_or(u32::MAX);
                host.note(code, value);
            }
            return Err(error);
        }
    }
    // The context switch watchdog.
    host.write32(FECS_MAILBOX0, 0)?;
    host.write32(FECS_METHOD_DATA, 0x7fff_ffff)?;
    host.write32(FECS_METHOD_PUSH, 0x21)?;
    let mut sizes = [0; 3];
    for (index, method) in [
        FECS_METHOD_DISCOVER_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_ZCULL_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_PM_IMAGE_SIZE,
    ]
    .into_iter()
    .enumerate()
    {
        host.write32(FECS_MAILBOX0, 0)?;
        host.write32(FECS_METHOD_DATA, 0)?;
        host.write32(FECS_METHOD_PUSH, method)?;
        sizes[index] = wait(host, |host| {
            let value = host.read32(FECS_MAILBOX0)?;
            Ok(Some(value).filter(|value| *value != 0 && !is_pri_fault_word(*value)))
        })?;
        host.note(note::CONTEXT_SIZES + index as u32, sizes[index]);
    }
    let [main, zcull, pm] = sizes;
    Ok(ContextSizes { main, zcull, pm })
}

/// Whether the sequence has run on boards with PCI device id `device`: only on the Tesla P100 PCIe
/// 16 GB. The 12 GB and SXM2 boards have the same chip.
pub const fn board_tested(device: u16) -> bool {
    device == 0x15f8
}

/// Whether the PMU wants debug signatures: bit 20 of its fuse word. The PMU must be out of reset.
pub fn pmu_debug<H: Host>(host: &mut H) -> Result<bool, Error> {
    if read(host, PMC_ENABLE)? & PMC_ENABLE_PMU == 0 {
        return Err(Error::Absent);
    }
    let debug = read(host, PMU + 0xc08)? >> 20 & 1;
    host.note(note::PMU_DEBUG, debug);
    Ok(debug != 0)
}

/// Runs one step under its stage number.
fn step<H: Host, T>(
    host: &mut H,
    stage: Stage,
    run: impl FnOnce(&mut H) -> Result<T, Error>,
) -> Result<T, Error> {
    host.note(note::STAGE, stage as u32);
    let result = run(host);
    if let Err(error) = &result {
        host.note(note::FAILED_STAGE, stage as u32);
        host.note(note::FAILED_ERROR, error.errno() as u32);
        readouts(host);
    }
    result
}

#[inline(never)]
fn write_memory<H: Host>(host: &mut H, layout: Layout, images: &Images<'_>) -> Result<(), Error> {
    let room = images.load.len().max(images.unload.image.len());
    if images.region.len() != layout.region_bytes() as usize
        || images.tables.len() != layout.table_bytes()
        || room > CODE_BYTES
    {
        return Err(Error::Firmware);
    }
    if let Some(shadow) = layout.shadow() {
        store_image(host, shadow, images.region)?;
        pmu_start::write_surface(host, layout.surface())?;
    }
    store_image(host, layout.wpr(), images.region)?;
    store_image(host, layout.code(), images.load)?;
    store_image(host, layout.instance(), images.tables)?;
    for buffer in [layout.mmu_write(), layout.mmu_read()] {
        store(host, buffer, (0..MMU_BUFFER_BYTES / 4).map(|_| 0))?;
    }
    Ok(())
}

/// The PMU binds the instance block and takes the unload bootloader. Until this has worked nothing
/// is protected.
fn prove_pmu<H: Host>(host: &mut H, layout: Layout, unload: Unload<'_>) -> Result<(), Error> {
    let staged = reset_pmu(host)
        .and_then(|()| bind_pmu(host, layout.instance()))
        .and_then(|()| load_bootloader(host, unload.firmware));
    reset_pmu(host).and(staged)?;
    host.note(note::PMU_PROOF, 1);
    Ok(())
}

fn cycle_graphics<H: Host>(host: &mut H, session: &mut Session) -> Result<(), Error> {
    let (graphics, _) = devices(host)?;
    if graphics == 0 {
        return Err(Error::Absent);
    }
    let bits = graphics | PMC_ENABLE_FIFO;
    session.reset_mask = bits;
    for value in [0, bits] {
        mask(host, PMC_ENABLE, bits, value)?;
        host.read32(PMC_ENABLE)?;
        host.delay_us(2);
    }
    Ok(())
}

/// The hub MMU's debug buffers, which PGRAPH's setup copies into the GPC MMUs. The addresses found
/// here belong to the previous driver.
fn set_mmu_buffers<H: Host>(host: &mut H, session: &mut Session) -> Result<(), Error> {
    for (slot, register) in
        session
            .mmu
            .iter_mut()
            .zip([FB_MMU_CTRL, FB_MMU_BUFFER_SIZE, FB_MMU_WRITE, FB_MMU_READ])
    {
        *slot = read(host, register)?;
    }
    session.mmu_changed = true;
    let layout = session.layout;
    let [write, read_buffer] = [layout.mmu_write(), layout.mmu_read()].map(|at| (at >> 8) as u32);
    write_mmu_buffers(host, [0x1800, 0x4_0000, write, read_buffer])
}

fn write_mmu_buffers<H: Host>(host: &mut H, words: [u32; 4]) -> Result<(), Error> {
    let [control, size, write, read_buffer] = words;
    mask(host, FB_MMU_CTRL, 0x1800, control)?;
    host.write32(FB_MMU_WRITE, write)?;
    host.write32(FB_MMU_READ, read_buffer)?;
    mask(host, FB_MMU_BUFFER_SIZE, 0x6_0000, size)?;
    let kept = host.read32(FB_MMU_CTRL)? & 0x1800 == control & 0x1800
        && host.read32(FB_MMU_BUFFER_SIZE)? & 0x6_0000 == size & 0x6_0000
        && host.read32(FB_MMU_WRITE)? == write
        && host.read32(FB_MMU_READ)? == read_buffer;
    if kept {
        Ok(())
    } else {
        Err(Error::Fault)
    }
}

fn run<H: Host>(
    host: &mut H,
    session: &mut Session,
    images: &Images<'_>,
    pmu: Option<PmuFirmware<'_>>,
    init_graphics: impl FnOnce(&mut H) -> Result<(), Error>,
) -> Result<ContextSizes, Error> {
    let layout = session.layout;
    step(host, Stage::Memory, |host| {
        write_memory(host, layout, images)
    })?;
    session.pmu_used = true;
    step(host, Stage::PmuProof, |host| {
        prove_pmu(host, layout, images.unload)
    })?;
    step(host, Stage::Reset, |host| cycle_graphics(host, session))?;
    step(host, Stage::Enable, |host| {
        host.write32(PMC_ENABLE, u32::MAX)?;
        let enabled = host.read32(PMC_ENABLE)?;
        host.note(note::PMC_ENABLED, enabled);
        Ok(())
    })?;
    step(host, Stage::MmuBuffers, |host| {
        set_mmu_buffers(host, session)
    })?;
    step(host, Stage::GraphicsInit, init_graphics)?;
    let Some(mut pmu) = pmu else {
        step(host, Stage::AcrLoad, |host| {
            load_acr(host, session, images.load_firmware)
        })?;
        return step(host, Stage::Falcons, start_graphics_falcons);
    };
    step(host, Stage::AcrLoad, |host| {
        pmu_start::voltage(host, &mut session.voltage)?;
        session.voltage_known = true;
        for &word in &session.voltage {
            host.note(note::VOLTAGE_BEFORE, word);
        }
        load_acr(host, session, images.load_firmware)
    })?;
    step(host, Stage::PmuFirmware, |host| {
        pmu_start::start(host, session, &mut pmu)
    })?;
    step(host, Stage::Requests, |host| {
        pmu_start::request_graphics(host, session, pmu.transport)
    })?;
    step(host, Stage::Falcons, |host| {
        let sizes = start_graphics_falcons(host)?;
        pmu_start::check_voltage(host, &session.voltage)?;
        Ok(sizes)
    })
}

/// Starts FECS and GPCCS. `init_graphics` is PGRAPH's setup
/// ([`gp100_gr_init::init`](super::gp100_gr_init::init)). No channel may exist. `pmu` belongs to a
/// layout [with the PMU's firmware](Layout::with_pmu_firmware) and to no other.
///
/// An error leaves nothing behind that [`stop`] can undo: it has run by then, and its own error is
/// in the notes. `session` keeps what a later `stop` needs.
#[inline(never)]
pub fn start<H: Host>(
    host: &mut H,
    session: &mut Session,
    layout: Layout,
    images: &Images<'_>,
    pmu: Option<PmuFirmware<'_>>,
    init_graphics: impl FnOnce(&mut H) -> Result<(), Error>,
) -> Result<ContextSizes, Error> {
    // Until the bounds are read.
    session.protected = true;
    let (found, pmc_enable) = step(host, Stage::Check, |host| {
        if pmu.is_some() != layout.pmu_firmware {
            return Err(Error::Firmware);
        }
        let found = regions(host)?;
        session.protected = found.into_iter().any(protects);
        if session.protected {
            return Err(Error::Protected);
        }
        check_idle(host)?;
        Ok((found, read(host, PMC_ENABLE)?))
    })?;
    session.layout = layout;
    session.regions = found;
    session.pmc_enable = pmc_enable;
    session.reset_mask = 0;
    session.mmu_changed = false;
    session.pmu_used = false;
    session.acr_ran = false;
    session.pmu_runs = false;
    session.voltage_known = false;
    let result = run(host, session, images, pmu, init_graphics);
    if let Err(error) = result {
        let unexpected = matches!(error, Error::Voltage | Error::PmuFirmware);
        session.distrusted |= session.pmu_runs || unexpected;
        let _ = stop(host, session, Some(images.unload));
    }
    result
}

/// Compares the voltage while the card is in use. A change stops the PMU for good. FECS and GPCCS need
/// no PMU, so what runs may end by itself. Without a running PMU firmware this touches nothing.
#[inline(never)]
pub fn check_in_use<H: Host>(host: &mut H, session: &mut Session) -> Result<(), Error> {
    if !session.pmu_runs {
        return Ok(());
    }
    let result = pmu_start::check_voltage(host, &session.voltage);
    if result.is_err() {
        session.pmu_runs = false;
        session.distrusted = true;
    }
    result
}

/// The first reset stops an ACR that did not halt, before the unload image takes its code page. The
/// caller resets the PMU after it.
fn unload_acr<H: Host>(host: &mut H, layout: Layout, unload: Unload<'_>) -> Result<(), Error> {
    reset_pmu(host)
        .and_then(|()| store_image(host, layout.code(), unload.image))
        .and_then(|()| reset_pmu(host))
        .and_then(|()| bind_pmu(host, layout.instance()))
        .and_then(|()| load_bootloader(host, unload.firmware))
        .and_then(|()| run_acr(host, unload.firmware.boot_address))
}

fn reset_graphics<H: Host>(host: &mut H, bits: u32) -> Result<(), Error> {
    mask(host, PMC_ENABLE, bits, 0)?;
    if host.read32(PMC_ENABLE)? & bits != 0 {
        return Err(Error::Fault);
    }
    Ok(())
}

/// `Error::Protected` also when the bounds cannot be read.
fn check_released<H: Host>(host: &mut H, before: [(u64, u64); 2]) -> Result<(), Error> {
    let after = regions(host).map_err(|_| Error::Protected)?;
    for (code, (was, now)) in (note::WPR_BEFORE_AFTER..)
        .step_by(4)
        .zip(before.into_iter().zip(after))
    {
        for (code, bound) in (code..).zip([was.0, was.1, now.0, now.1]) {
            host.note(code, (bound >> 16) as u32);
        }
    }
    if after.into_iter().any(protects) {
        return Err(Error::Protected);
    }
    Ok(())
}

fn restore_enables<H: Host>(host: &mut H, value: u32) -> Result<(), Error> {
    host.write32(PMC_ENABLE, value)?;
    if host.read32(PMC_ENABLE)? != value {
        return Err(Error::Fault);
    }
    Ok(())
}

/// Takes the PMU back, and with it the region if the ACR ran. Returns how that went and whether the
/// regions are free. A failed try is repeated once, except when the board refuses the image: that
/// answer does not change. When nothing but the last PMU reset failed, only that is repeated.
#[inline(never)]
fn release<H: Host>(
    host: &mut H,
    session: &Session,
    unload: Option<Unload<'_>>,
) -> (Result<(), Error>, Result<(), Error>) {
    let report = |host: &mut H, result: Result<(), Error>| {
        if session.acr_ran {
            let errno = result.map_or_else(Error::errno, |()| 0);
            host.note(note::UNLOAD_RESULT, errno as u32);
        }
        result
    };
    let attempt = |host: &mut H| {
        let unloaded = match unload {
            _ if !session.acr_ran => Ok(()),
            Some(unload) => unload_acr(host, session.layout, unload),
            None => Err(Error::Firmware),
        };
        let reset = reset_pmu(host);
        let result = report(host, reset.and(unloaded));
        (unloaded, result, check_released(host, session.regions))
    };
    let (unloaded, result, released) = attempt(host);
    if result == Err(Error::Refused) || result.and(released).is_ok() {
        return (result, released);
    }
    if unloaded.and(released).is_ok() {
        let reset = reset_pmu(host);
        return (report(host, reset), released);
    }
    let (_, result, released) = attempt(host);
    (result, released)
}

/// Stops the falcons, releases the region and restores the registers. The caller has stopped every
/// channel. Every step runs even when an earlier one failed; the first error is returned. A second
/// call does nothing. Without `unload` the falcons still stop, but the region stays protected.
#[inline(never)]
pub fn stop<H: Host>(
    host: &mut H,
    session: &mut Session,
    unload: Option<Unload<'_>>,
) -> Result<(), Error> {
    // The first use of the PMU comes before every other change that needs undoing.
    if !session.pmu_used {
        return Ok(());
    }
    let mut failures = 0;
    let mut result = Ok(());
    let mut keep = |bit: u32, outcome: Result<(), Error>| {
        if outcome.is_err() {
            failures |= 1 << bit;
            result = result.and(outcome);
        }
    };
    // The PMU's firmware goes first: nothing else may change under it. After a fault the comparison
    // has been made already.
    if session.pmu_runs {
        if !session.distrusted {
            keep(6, pmu_start::check_voltage(host, &session.voltage));
        }
        keep(5, reset_pmu(host));
    }
    if session.reset_mask != 0 {
        keep(0, reset_graphics(host, session.reset_mask));
    }
    if session.mmu_changed {
        keep(1, write_mmu_buffers(host, session.mmu));
    }
    let (unloaded, released) = release(host, session, unload);
    keep(2, unloaded);
    keep(3, released);
    session.protected = released.is_err();
    if session.voltage_known {
        keep(6, pmu_start::check_voltage(host, &session.voltage));
    }
    if session.reset_mask != 0 {
        keep(4, restore_enables(host, session.pmc_enable));
    }
    session.reset_mask = 0;
    session.mmu_changed = false;
    session.pmu_used = false;
    session.acr_ran = false;
    session.pmu_runs = false;
    session.voltage_known = false;
    session.distrusted |= failures & (1 << 5 | 1 << 6) != 0;
    host.note(note::STOP_FAILURES, failures);
    if result.is_err() {
        readouts(host);
    }
    result
}

/// [`stop`] after a good start, when something that needs the falcons failed before the card was in
/// use, such as the golden context. If the PMU's firmware ran, it does not run again before somebody
/// has looked at the card. The mark comes last, because `stop` compares the voltage without it.
pub fn stop_after_failure<H: Host>(
    host: &mut H,
    session: &mut Session,
    unload: Option<Unload<'_>>,
) -> Result<(), Error> {
    let firmware_ran = session.pmu_runs;
    let result = stop(host, session, unload);
    session.distrusted |= firmware_ran;
    result
}

#[cfg(test)]
#[path = "gp100_secure_boot_tests.rs"]
mod tests;
