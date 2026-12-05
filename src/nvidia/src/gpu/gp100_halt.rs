//! GP100 PMU halt evidence: the falcon state of a halted (or silent) PMU, read before anything
//! disables it. Filled by the always-on guard in its timer callback the moment it sees CPUCTL
//! halted, before the trip (`kernel/gp100_guard.rs`, lock-free accessors), and by the timeout
//! diagnosis while the PMU is still enabled (`kernel/gp100_pmu.rs`).
//!
//! Public sources for every register (nothing here comes from NVIDIA's binaries):
//! - falcon registers at PMU + 0x000..0x240 and the ICD (in-circuit debug) read of the internal
//!   registers: nvgpu `hw_falcon_gp10b.h` and `gk20a_falcon_dump_stats`
//!   (hal/falcon/falcon_gk20a_fusa.c), register indices from `falcon_gk20a.h`
//!   (FALCON_REG_SP 20, PC 21, IMB 22, DMB 23, CSW 24, CTX 27, EXCI 28), ICD_CMD 0x200 with
//!   opcode RREG 0x8 and the index at bits 12:8, the value in ICD_RDATA 0x20c;
//! - TRACEIDX 0x148 (bits 23:16 the number of entries) and TRACEPC 0x14c (bits 23:0), entry 0
//!   the most recent branch: nvgpu `gk20a_falcon_dump_pc_trace`, Nouveau gm200_flcn_tracepc;
//! - EXTERRSTAT 0x16c (bit 31 valid) and EXTERRADDR 0x168, the PMU mailboxes 0x450 + 4 x i
//!   (12), the PMU debug registers 0x5c0 + 4 x i (4), the PMU's own BAR0 master error status
//!   0x7b0 with its address, data, timeout and control 0x7a0..0x7ac, FECS and host errors
//!   0x988 and 0x990: nvgpu `hw_pwr_gp10b.h` and `gk20a_pmu_dump_falcon_stats`
//!   (hal/pmu/pmu_gk20a.c), which reads the address registers only when the status is set.
//!   nvgpu names one mailbox value: PMU mailbox 6 = 0xdeaddead is a mode mismatch
//!   (`PMU_MODE_MISMATCH_STATUS_*`, pmu_gk20a.h). No public source found gives the meaning of
//!   falcon MAILBOX0/1 after an RTOS halt (nvgpu writes the boot arguments there before start).
//!
//! - the PMGR I2C port of the P100's power monitors (`PORT`, absolute BAR0 addresses, reads
//!   only): its CNTL and override registers (`gp100_power_sensor::cntl_reg`/`override_reg`,
//!   nouveau's gm200 i2c pad layout as in report 35), the word 0xd7a0 + 4 x port (which reads
//!   0xcf for this port under NVIDIA's driver; its meaning as a priv level mask is from memory,
//!   not checked), 0xd7d0, and 0xd794/0xd798 (NVIDIA's host reads them and writes them back
//!   unchanged). Added for the PMGR_LOAD halt (report 37 addendum).
//!
//! The ICD reads are made only when CPUCTL shows the falcon halted (nvgpu reads them on a halt);
//! otherwise their words are `NOT_READ`.
use super::registers::RegisterIo;

/// PMU falcon base.
pub const PMU: u32 = 0x10_a000;
/// CPUCTL halted bit.
const HALTED: u32 = 1 << 4;
/// A word not read (condition not met) or a failed read.
pub const NOT_READ: u32 = u32::MAX;

/// Falcon registers, in order: CPUCTL, MAILBOX0, MAILBOX1, IRQSTAT, IRQMASK, IRQDEST, OS,
/// IDLESTATE, DEBUG1, DEBUGINFO, SCTL.
pub const FALCON: [u32; 11] = [
    0x100, 0x040, 0x044, 0x008, 0x018, 0x01c, 0x080, 0x04c, 0x090, 0x094, 0x240,
];
/// Queue positions: HPQ head, HPQ tail, LPQ head, LPQ tail, MSGQ head, MSGQ tail.
pub const QUEUES: [u32; 6] = [0x4a0, 0x4b0, 0x4a4, 0x4b4, 0x4c8, 0x4cc];
/// ICD register indices read on a halt: PC, SP, EXCI, CSW, CTX, IMB, DMB.
pub const ICD: [u32; 7] = [21, 20, 28, 24, 27, 22, 23];
const ICD_CMD: u32 = 0x200;
const ICD_RDATA: u32 = 0x20c;
const ICD_RREG: u32 = 0x8;
const TRACEIDX: u32 = 0x148;
const TRACEPC: u32 = 0x14c;
/// Trace entries kept.
pub const TRACE_ENTRIES: usize = 8;
const EXTERRSTAT: u32 = 0x16c;
const EXTERRADDR: u32 = 0x168;
const BAR0_ERROR_STATUS: u32 = 0x7b0;
/// BAR0 master address, data, timeout, control (read only when the status is non-zero).
const BAR0_DETAIL: [u32; 4] = [0x7a0, 0x7a4, 0x7a8, 0x7ac];
const BAR0_FECS_ERROR: u32 = 0x988;
const BAR0_HOST_ERROR: u32 = 0x990;
const MAILBOXES: u32 = 12;
const MAILBOX_BASE: u32 = 0x450;
const DEBUGS: u32 = 4;
const DEBUG_BASE: u32 = 0x5c0;
/// The I2C port of the power monitors in the recorded P100 layout (VBIOS CCB, report 35).
pub const PMGR_PORT: u8 = 2;
/// The port's registers read in a dump (absolute BAR0): CNTL, override, 0xd7a0 + 4 x port,
/// 0xd7d0, 0xd794, 0xd798.
pub const PORT: [u32; 6] = [
    super::gp100_power_sensor::cntl_reg(PMGR_PORT),
    super::gp100_power_sensor::override_reg(PMGR_PORT),
    0xd7a0 + 4 * PMGR_PORT as u32,
    0xd7d0,
    0xd794,
    0xd798,
];

/// Word ranges of a dump, one note code each (`kernel/gp100_pmu.rs`, `note::HALT_*`).
pub mod range {
    use core::ops::Range;
    /// `FALCON` in order.
    pub const FALCON: Range<usize> = 0..11;
    /// EXTERRSTAT, EXTERRADDR (valid only), BAR0 error status, BAR0 address, data, timeout,
    /// control (status set only), FECS error, host error.
    pub const ERROR: Range<usize> = 11..20;
    /// `QUEUES` in order.
    pub const QUEUES: Range<usize> = 20..26;
    /// PMU mailboxes 0..11.
    pub const MAILBOX: Range<usize> = 26..38;
    /// PMU debug 0..3.
    pub const DEBUG: Range<usize> = 38..42;
    /// `ICD` in order (halted only).
    pub const ICD: Range<usize> = 42..49;
    /// TRACEIDX, then up to eight TRACEPC entries (most recent first).
    pub const TRACE: Range<usize> = 49..58;
    /// `PORT` in order.
    pub const PORT: Range<usize> = 58..64;
}
/// Words of one dump.
pub const WORDS: usize = range::PORT.end;

/// MSGQ head and tail inside a dump.
pub const fn msgq(dump: &[u32; WORDS]) -> (u32, u32) {
    (dump[range::QUEUES.start + 4], dump[range::QUEUES.start + 5])
}

fn get(io: &mut impl RegisterIo, offset: u32) -> u32 {
    io.read32(PMU + offset).unwrap_or(NOT_READ)
}

/// Reads the dump into `out` (every word written). Reads only, except the ICD command writes
/// (halted falcon only) and the TRACEIDX index writes, as nvgpu's dump does.
#[inline(never)]
pub fn capture(io: &mut impl RegisterIo, out: &mut [u32; WORDS]) {
    let mut at = 0;
    for &offset in &FALCON {
        out[at] = get(io, offset);
        at += 1;
    }
    let exterr = get(io, EXTERRSTAT);
    out[at] = exterr;
    out[at + 1] = if exterr != NOT_READ && exterr & (1 << 31) != 0 {
        get(io, EXTERRADDR)
    } else {
        NOT_READ
    };
    let bar0 = get(io, BAR0_ERROR_STATUS);
    out[at + 2] = bar0;
    at += 3;
    for &offset in &BAR0_DETAIL {
        out[at] = if bar0 != 0 && bar0 != NOT_READ {
            get(io, offset)
        } else {
            NOT_READ
        };
        at += 1;
    }
    out[at] = get(io, BAR0_FECS_ERROR);
    out[at + 1] = get(io, BAR0_HOST_ERROR);
    at += 2;
    for &offset in &QUEUES {
        out[at] = get(io, offset);
        at += 1;
    }
    for index in 0..MAILBOXES {
        out[at] = get(io, MAILBOX_BASE + 4 * index);
        at += 1;
    }
    for index in 0..DEBUGS {
        out[at] = get(io, DEBUG_BASE + 4 * index);
        at += 1;
    }
    let cpuctl = out[range::FALCON.start];
    let halted = cpuctl != NOT_READ && cpuctl & HALTED != 0;
    for &index in &ICD {
        out[at] = if halted && io.write32(PMU + ICD_CMD, ICD_RREG | (index << 8)).is_ok() {
            get(io, ICD_RDATA)
        } else {
            NOT_READ
        };
        at += 1;
    }
    let traceidx = get(io, TRACEIDX);
    out[at] = traceidx;
    at += 1;
    let entries = if traceidx == NOT_READ {
        0
    } else {
        ((traceidx >> 16) & 0xff).min(TRACE_ENTRIES as u32)
    };
    for entry in 0..TRACE_ENTRIES as u32 {
        out[at] = if entry < entries && io.write32(PMU + TRACEIDX, entry).is_ok() {
            get(io, TRACEPC)
        } else {
            NOT_READ
        };
        at += 1;
    }
    for &address in &PORT {
        out[at] = io.read32(address).unwrap_or(NOT_READ);
        at += 1;
    }
    debug_assert_eq!(at, WORDS);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use nv_rs_abi::NvStatus;
    use std::{collections::BTreeMap, vec::Vec};

    /// Registers return `offset ^ 0x5a5a_0000` unless set; writes are logged; ICD_RDATA returns
    /// the last ICD index | 0xc0de_0000; TRACEPC returns the last index | 0x7000_0000.
    #[derive(Default)]
    struct Mock {
        values: BTreeMap<u32, u32>,
        writes: Vec<(u32, u32)>,
        icd: u32,
        trace: u32,
    }

    impl RegisterIo for Mock {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            Ok(match offset.wrapping_sub(PMU) {
                ICD_RDATA => 0xc0de_0000 | self.icd,
                TRACEPC => 0x7000_0000 | self.trace,
                _ => *self.values.get(&offset).unwrap_or(&(offset ^ 0x5a5a_0000)),
            })
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.writes.push((offset, value));
            match offset.wrapping_sub(PMU) {
                ICD_CMD => self.icd = (value >> 8) & 0x1f,
                TRACEIDX => self.trace = value,
                _ => {}
            }
            Ok(())
        }
    }

    #[test]
    fn ranges_tile_the_dump() {
        let ranges = [
            range::FALCON,
            range::ERROR,
            range::QUEUES,
            range::MAILBOX,
            range::DEBUG,
            range::ICD,
            range::TRACE,
            range::PORT,
        ];
        let mut end = 0;
        for range in ranges {
            assert_eq!(range.start, end);
            end = range.end;
        }
        assert_eq!(end, WORDS);
        assert_eq!(range::FALCON.len(), FALCON.len());
        assert_eq!(range::QUEUES.len(), QUEUES.len());
        assert_eq!(range::ICD.len(), ICD.len());
        assert_eq!(range::TRACE.len(), 1 + TRACE_ENTRIES);
        assert_eq!(range::MAILBOX.len(), MAILBOXES as usize);
        assert_eq!(range::DEBUG.len(), DEBUGS as usize);
        assert_eq!(range::PORT.len(), PORT.len());
        assert_eq!(PORT[..3], [0xd040, 0xd054, 0xd7a8]);
    }

    #[test]
    fn halted_falcon_full_dump() {
        let mut mock = Mock::default();
        mock.values.insert(PMU + 0x100, 0x50);
        mock.values.insert(PMU + EXTERRSTAT, 0x8000_0001);
        mock.values.insert(PMU + BAR0_ERROR_STATUS, 1);
        mock.values.insert(PMU + TRACEIDX, 0x0010_0003);
        mock.values.insert(PMU + 0x4c8, 3);
        mock.values.insert(PMU + 0x4cc, 1);
        let mut out = [0; WORDS];
        capture(&mut mock, &mut out);
        assert_eq!(out[0], 0x50);
        assert_eq!(out[range::FALCON.start + 1], (PMU + 0x040) ^ 0x5a5a_0000);
        assert_eq!(out[range::ERROR.start], 0x8000_0001);
        assert_eq!(
            out[range::ERROR.start + 1],
            (PMU + EXTERRADDR) ^ 0x5a5a_0000
        );
        assert_eq!(out[range::ERROR.start + 2], 1);
        assert_eq!(out[range::ERROR.start + 3], (PMU + 0x7a0) ^ 0x5a5a_0000);
        assert_eq!(out[range::ERROR.start + 6], (PMU + 0x7ac) ^ 0x5a5a_0000);
        assert_eq!(
            out[range::ERROR.start + 8],
            (PMU + BAR0_HOST_ERROR) ^ 0x5a5a_0000
        );
        assert_eq!(msgq(&out), (3, 1));
        assert_eq!(out[range::MAILBOX.start + 6], (PMU + 0x468) ^ 0x5a5a_0000);
        assert_eq!(out[range::DEBUG.end - 1], (PMU + 0x5cc) ^ 0x5a5a_0000);
        for (word, index) in out[range::ICD].iter().zip(ICD) {
            assert_eq!(*word, 0xc0de_0000 | index);
        }
        assert_eq!(out[range::TRACE.start], 0x0010_0003);
        // Sixteen entries reported, eight kept, most recent first.
        for (entry, word) in out[range::TRACE.start + 1..range::TRACE.end]
            .iter()
            .enumerate()
        {
            assert_eq!(*word, 0x7000_0000 | entry as u32);
        }
        // Only ICD commands and trace indices were written.
        assert_eq!(mock.writes.len(), ICD.len() + TRACE_ENTRIES);
        assert_eq!(mock.writes[0], (PMU + ICD_CMD, 0x8 | (21 << 8)));
        assert!(mock
            .writes
            .iter()
            .all(|&(offset, _)| offset == PMU + ICD_CMD || offset == PMU + TRACEIDX));
        // The port words are plain reads of the absolute addresses.
        for (word, address) in out[range::PORT].iter().zip(PORT) {
            assert_eq!(*word, address ^ 0x5a5a_0000);
        }
    }

    #[test]
    fn running_falcon_skips_icd_and_conditional_words() {
        let mut mock = Mock::default();
        mock.values.insert(PMU + 0x100, 0x40);
        mock.values.insert(PMU + EXTERRSTAT, 0x1);
        mock.values.insert(PMU + BAR0_ERROR_STATUS, 0);
        mock.values.insert(PMU + TRACEIDX, 0x0002_0000);
        let mut out = [0; WORDS];
        capture(&mut mock, &mut out);
        assert_eq!(out[range::ERROR.start + 1], NOT_READ);
        assert!(out[range::ERROR.start + 3..range::ERROR.start + 7]
            .iter()
            .all(|&word| word == NOT_READ));
        assert!(out[range::ICD].iter().all(|&word| word == NOT_READ));
        assert_eq!(out[range::TRACE.start + 1], 0x7000_0000);
        assert_eq!(out[range::TRACE.start + 2], 0x7000_0001);
        assert!(out[range::TRACE.start + 3..range::TRACE.end]
            .iter()
            .all(|&word| word == NOT_READ));
        assert!(mock
            .writes
            .iter()
            .all(|&(offset, _)| offset == PMU + TRACEIDX));
        assert_eq!(mock.writes.len(), 2);
    }

    #[test]
    fn dead_device_reads_not_read() {
        struct Dead;
        impl RegisterIo for Dead {
            fn read32(&mut self, _: u32) -> Result<u32, NvStatus> {
                Err(NvStatus(0xffff))
            }
            fn write32(&mut self, _: u32, _: u32) -> Result<(), NvStatus> {
                Err(NvStatus(0xffff))
            }
        }
        let mut out = [0; WORDS];
        capture(&mut Dead, &mut out);
        assert!(out.iter().all(|&word| word == NOT_READ));
    }
}
