//! The PERF records of a Tesla P100 (GP100) for NVIDIA's signed PMU firmware, from the card's own
//! VBIOS.
//!
//! The firmware gets these VBIOS tables as board object groups of the PERF unit:
//!
//! | class | group | VBIOS table |
//! |---|---|---|
//! | 0x1c | P-states | BIT `P` +0x00 |
//! | 0x1b | virtual P-states | BIT `P` +0x38 |
//! | 0x19 | VFE variables | BIT `P` +0x20, and the fuse fields of BIT `V` |
//! | 0x1a | VFE equations | BIT `P` +0x20 |
//!
//! Evidence: [O] — the first version (#2277) was matched against the stock 580.196.07 super-surface of
//! two Tesla P100-PCIE-16GB (VBIOS 86.00.41.00.06), read back from VRAM after a stock init with the
//! card unbound (the surface holds its own VRAM address at +0x10600), and their VBIOS (PROM window).
//! `gp100_perf_records_equal_the_recorded_ones` compares this one with a recording.
//!
//! Layouts and places are GV100's, so `gv100_pmu_tables` writes the groups. `gp100_perf_tables` has
//! read and checked the tables before. This file has what is different on GP100 (`GP100`) and the
//! checks that the parsers do not make: see `PerfRecords::new`.
//!
//! This builds bytes. It sends nothing and reads and writes no register. A table that is not as
//! expected gives an error.

use super::{
    gp100_clock_plan::P0_LEVEL,
    gp100_clock_tables::DOMAIN_COUNT,
    gp100_perf_tables::VAR_SENSED_FUSE,
    gp100_vbios_tables::{Gp100Rom, Gp100Tables},
    gv100_pmu_tables::{self as shared, Group, PerfChip, Vbios},
    rom_bit,
};
use crate::le::idx;

const GP100: PerfChip = PerfChip {
    // The last domain is PCIEGENCLK. Its values are PCIe generations.
    clocks: DOMAIN_COUNT - 1,
    volt_rails: 2,
    drops_unusable: true,
    // `nvml_ctrl` knows this header byte as CUDA_MAX.
    named_15: NAMED[3],
    // [O] in the bytes NVIDIA's first SET sends. The super-surface has 0xff there later.
    unnamed: 0x28,
    low_mask: 0xfff, // [O]
    // What the masks of the shared writer hold. A P100 has 78 [O].
    max_equations: 128,
};

/// The header bytes of the virtual P-state table that are sent, each with the number of a row or 0xff.
const NAMED: [usize; 4] = [6, 7, 8, 11];

/// The bits of the two clocks in a word of a virtual P-state. What the others are is not known.
const CLOCK_BITS: u32 = 0xfff << 14 | 0xfff;

/// The groups, in the order in which NVIDIA's driver sends them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PerfGroup {
    Pstates,
    VirtualPstates,
    VfeVariables,
    VfeEquations,
}

impl PerfGroup {
    pub const ALL: [Self; 4] = [
        Self::Pstates,
        Self::VirtualPstates,
        Self::VfeVariables,
        Self::VfeEquations,
    ];

    /// Class, place in the super-surface and length.
    pub fn window(self) -> Group {
        shared::GROUPS[self as usize]
    }
}

/// Why there is no record. The output is then untouched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The VBIOS has no BIT table where the parsed one was.
    NoBit,
    /// The P-state table has no P0.
    NoP0,
    /// This row of the virtual P-states is behind one without a usable P-state, or has unknown bits.
    VirtualPstate(u8),
    /// This header byte of the virtual P-states names a row that has no object.
    Named(u8),
    /// This VFE variable of a fuse has a value whose place in the record is not known: see
    /// `PerfRecords::check_fuse_variables`.
    FuseVariable(u8),
    /// The shared writer does not know the shape of this group's table.
    Group(PerfGroup),
    /// The output is shorter than the group's window.
    Buffer,
}

/// The checked PERF tables of one card.
pub struct PerfRecords<'a> {
    vbios: Vbios<'a>,
    tables: &'a Gp100Tables<'a>,
}

impl<'a> PerfRecords<'a> {
    /// `tables` are the parsed tables of `rom`: the parsers have checked every row and every index
    /// from one table into another. This adds what the records need:
    /// - There is a P0.
    /// - The virtual P-states have no gap. A record goes by the number of its row and the group's header
    ///   has their count, so nothing tells how a table with a gap is sent.
    /// - The virtual P-states have no unknown bits.
    /// - The fuse variables have no value that the shared writer would leave out.
    /// - The shared writer takes all four tables.
    pub fn new(rom: &Gp100Rom<'a>, tables: &'a Gp100Tables<'a>) -> Result<Self, Refused> {
        let records = Self::unchecked(rom, tables)?;
        records.check()?;
        for group in PerfGroup::ALL {
            records
                .emit(group, |_, _| {})
                .ok_or(Refused::Group(group))?;
        }
        Ok(records)
    }

    /// The tables, without the checks of `new`.
    fn unchecked(rom: &Gp100Rom<'a>, tables: &'a Gp100Tables<'a>) -> Result<Self, Refused> {
        // As in the parsers, a pointer is a place in `rom`: none goes into the extended image.
        let vbios = rom_bit::locate_validated(rom.bytes())
            .and_then(|bit| Vbios::new(rom.bytes(), u32::try_from(bit).ok()?, u32::MAX, 0))
            .ok_or(Refused::NoBit)?;
        Ok(Self { vbios, tables })
    }

    fn check(&self) -> Result<(), Refused> {
        if self.tables.pstates.by_level(P0_LEVEL).is_none() {
            return Err(Refused::NoP0);
        }
        self.check_virtual_pstates()?;
        self.check_fuse_variables()
    }

    fn check_virtual_pstates(&self) -> Result<(), Refused> {
        let table = &self.tables.base_clocks;
        let mut usable = 0;
        for (index, row) in table.rows().enumerate() {
            let (level, words) = (row[0], row[1..].as_chunks::<4>().0);
            // As in stock (SD-210), P15 and the unused rows get no object.
            if !(1..=P0_LEVEL).contains(&level) {
                continue;
            }
            if usable != index
                || words
                    .iter()
                    .any(|word| idx::u32(word, 0) & !CLOCK_BITS != 0)
            {
                return Err(Refused::VirtualPstate(index as u8));
            }
            usable += 1;
        }
        for at in NAMED {
            let row = table.index_bytes().get(at - 6);
            if row.is_none_or(|&row| row != u8::MAX && usize::from(row) >= usable) {
                return Err(Refused::Named(at as u8));
            }
        }
        Ok(())
    }

    /// The fields are nvgpu's (`vbios_vfe_3x_var_entry_struct`). Of a fuse variable the writer sends
    /// 16 bits of the default value and no `hw_correction_offset`. It also leaves out the flag to use the
    /// default value for another fuse version (param0 bit 24). Two Tesla P100 PCIe 16 GB have it clear,
    /// so nobody has seen where a set one goes. The constant 1 at +0x14f is not a copy of it: stock
    /// sends the 1 for those two boards too [O].
    fn check_fuse_variables(&self) -> Result<(), Refused> {
        for index in 0..self.tables.vfe.variable_count() as u8 {
            let Some(variable) = self.tables.vfe.variable(index) else {
                break;
            };
            let (flags, default, offset) =
                (variable[12], idx::u32(variable, 13), idx::u32(variable, 21));
            if variable[0] == VAR_SENSED_FUSE
                && (flags & 1 != 0 || default >> 16 != 0 || offset != 0)
            {
                return Err(Refused::FuseVariable(index));
            }
        }
        Ok(())
    }

    /// Writes the bytes of `group`, as many as its window has.
    pub fn write(&self, group: PerfGroup, out: &mut [u8]) -> Result<(), Refused> {
        let out = out
            .get_mut(..group.window().region as usize)
            .ok_or(Refused::Buffer)?;
        idx::zero(out);
        self.emit(group, |at, byte| {
            if let Some(place) = out.get_mut(at as usize) {
                *place = byte;
            }
        })
        .ok_or(Refused::Group(group))
    }

    fn emit(&self, group: PerfGroup, mut sink: impl FnMut(u32, u8)) -> Option<()> {
        let vfe = &self.tables.vfe;
        let fuse = |id| {
            let (register, first, last) = vfe.field(id)?;
            let bits = u32::from(last) << 8 | u32::from(first);
            Some((bits, vfe.field_register(register)?))
        };
        shared::emit_perf(&self.vbios, &GP100, fuse, group.window(), &mut sink)
    }
}

#[cfg(test)]
#[path = "gp100_perf_records_tests.rs"]
pub(super) mod tests;
