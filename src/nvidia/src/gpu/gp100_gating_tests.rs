extern crate std;

use super::*;
use std::collections::BTreeMap;
use std::vec::Vec;

/// A P100 under our driver: every readable word at the value recorded under ours.
struct Card {
    regs: BTreeMap<u32, u32>,
    writes: Vec<(u32, u32)>,
    notes: Vec<(u32, u32)>,
}

impl Card {
    fn ours() -> Self {
        let mut regs = BTreeMap::new();
        regs.insert(BOOT0, GP100_BOOT0);
        regs.insert(PCI_ID, P100_PCI_ID);
        regs.insert(PMC_ENABLE, 0x5fec_f1f1);
        for entry in TABLE.iter().filter(|e| e.read_at != 0) {
            regs.insert(entry.read_at, entry.ours_read);
        }
        Self {
            regs,
            writes: Vec::new(),
            notes: Vec::new(),
        }
    }

    fn note(&self, code: u32) -> Option<u32> {
        self.notes
            .iter()
            .rev()
            .find(|(c, _)| *c == code)
            .map(|(_, v)| *v)
    }
}

impl GateIo for Card {
    fn read32(&mut self, register: u32) -> Result<u32, i32> {
        assert!(
            !(0x9a_0000..0x9b_0000).contains(&register),
            "broadcast read {register:#x}"
        );
        Ok(*self.regs.get(&register).unwrap_or(&0xbadf_5040))
    }

    fn write32(&mut self, register: u32, value: u32) -> Result<(), i32> {
        self.writes.push((register, value));
        // Model the read-back: the word reads what NVIDIA's driver reads after its write.
        if let Some(entry) = TABLE.iter().find(|e| e.write == register && e.read_at != 0) {
            self.regs.insert(entry.read_at, entry.stock_read);
        }
        if register == PMC_ENABLE {
            self.regs.insert(PMC_ENABLE, value);
        }
        Ok(())
    }

    fn note(&mut self, code: u32, value: u32) {
        self.notes.push((code, value));
    }
}

#[test]
fn table_shape() {
    let count = |g| TABLE.iter().filter(|e| e.group == g).count();
    assert_eq!(TABLE.len(), 144);
    assert_eq!(count(GROUP_MEM), 23);
    assert_eq!(count(GROUP_FBPA), 2);
    assert_eq!(count(GROUP_HOST), 14);
    assert_eq!(count(GROUP_GR), 105);
    // No clock-area, voltage, PMU or display-range address; every write is a known value once.
    for entry in TABLE {
        assert!(!(0x13_7000..0x13_8000).contains(&entry.write));
        assert!(!(0x2_0340..0x2_0350).contains(&entry.write));
        assert!(!(0x10_a000..0x10_b000).contains(&entry.write));
        assert!(!(0x61_0000..0x70_0000).contains(&entry.write));
        assert_eq!(TABLE.iter().filter(|e| e.write == entry.write).count(), 1);
        assert!(accepted_before(entry, entry.stock_read) || entry.read_at == 0);
        assert!(accepted_before(entry, entry.ours_read) || entry.read_at == 0);
    }
    // The FBPA broadcast words are never read.
    assert!(TABLE
        .iter()
        .filter(|e| e.group == GROUP_FBPA)
        .all(|e| e.read_at == 0));
}

#[test]
fn zero_touches_nothing() {
    let mut card = Card::ours();
    assert_eq!(apply(&mut card, 0), Ok(Outcome::default()));
    assert!(card.writes.is_empty() && card.notes.is_empty());
}

#[test]
fn read_only_writes_nothing() {
    let mut card = Card::ours();
    let out = apply(&mut card, READ_ONLY).unwrap();
    assert_eq!(out.written, 0);
    assert!(card.writes.is_empty());
    assert_eq!(card.note(note::RESULT), Some(READ_ONLY));
    assert_eq!(card.note(note::PMC_BEFORE), Some(0x5fec_f1f1));
    // GR: 99 readable words, 5 already at NVIDIA's value under ours.
    assert_eq!(card.note(note::GR_COUNTS), Some((5 << 20) | 99));
}

#[test]
fn all_groups_write_nvidias_values_in_its_order() {
    let mut card = Card::ours();
    let bits = TABLE_GROUPS | GROUP_PDISP;
    let out = apply(&mut card, bits).unwrap();
    assert_eq!(
        out,
        Outcome {
            written: bits,
            refused: 0,
            mismatches: 0
        }
    );
    let table: Vec<(u32, u32)> = TABLE.iter().map(|e| (e.write, e.value)).collect();
    assert_eq!(&card.writes[..table.len()], &table[..]);
    assert_eq!(card.writes.last(), Some(&(PMC_ENABLE, 0x1fec_f1f1)));
    assert_eq!(card.note(note::PMC_AFTER), Some(0x1fec_f1f1));
    assert_eq!(card.note(note::FE_AFTER), Some(0x4046));
    assert_eq!(card.note(note::FIFO_AFTER), Some(0xf40));
    assert_eq!(card.note(note::MISMATCHES), Some(0));
    assert_eq!(card.note(note::RESULT), Some(bits));
    let gr = card.note(note::GR_COUNTS).unwrap();
    assert_eq!((gr >> 10) & 0x3ff, 99);
}

#[test]
fn one_group_writes_only_its_words() {
    let mut card = Card::ours();
    apply(&mut card, GROUP_HOST).unwrap();
    assert_eq!(card.writes.len(), 14);
    assert!(card.writes.contains(&(0x26a4, 0xc242)));
    assert!(card.writes.contains(&(0x26ac, 0xf40)));
    assert!(!card.writes.iter().any(|&(r, _)| r == PMC_ENABLE));
}

#[test]
fn cold_reset_values_pass_by_rule() {
    // Card 0a cold under ours: 0x26a4 = 0, 0x26ac = 0x1ffbe (report 36).
    let mut card = Card::ours();
    card.regs.insert(0x26a4, 0);
    card.regs.insert(0x26ac, 0x1_ffbe);
    card.regs.insert(0x100d10, 0);
    card.regs.insert(0x17e050, 0xffff_fffe);
    let out = apply(&mut card, GROUP_HOST | GROUP_MEM).unwrap();
    assert_eq!(out.refused, 0);
    assert_eq!(out.written, GROUP_HOST | GROUP_MEM);
}

#[test]
fn memory_side_words_pass_after_our_cold_start() {
    // Both cards after our own cold start (2026-12-05, read-only): BLCG words 0, SLCG words with
    // every sub-unit clock running. The hub and crossbar SLCG words are not in nvgpu's lists.
    let cold = [
        (0x100d10, 0),
        (0x100d30, 0),
        (0x100d3c, 0),
        (0x100d48, 0),
        (0x100c98, 0),
        (0x1facb0, 0),
        (0x17e030, 0),
        (0x17e040, 0),
        (0x17e3e0, 0),
        (0x17e3c8, 0),
        (0x100d14, 0xffff_fffe),
        (0x100c9c, 0x1fe),
        (0x1facb4, 0x1fe),
        (0x17e050, 0xffff_fffe),
        (0x17e35c, 0xffff_fffe),
        (0x13c824, 0x7fff_fffe),
        (0x13dc08, 0xffff_fffe),
        (0x13c924, 0x7fff_fffe),
        (0x13cbe4, 0x1fff_fffe),
        (0x13c820, 0),
        (0x13dc04, 0),
        (0x13c920, 0),
        (0x13cbe0, 0),
    ];
    let mut card = Card::ours();
    let readable = TABLE
        .iter()
        .filter(|e| e.group == GROUP_MEM && e.read_at != 0)
        .count();
    assert_eq!(readable, cold.len());
    for (register, value) in cold {
        card.regs.insert(register, value);
    }
    let out = apply(&mut card, GROUP_MEM).unwrap();
    assert_eq!(out.refused, 0);
    assert_eq!(out.written, GROUP_MEM);
    // A bit outside the cold value still refuses the group.
    let mut card = Card::ours();
    card.regs.insert(0x1facb4, 0x200);
    assert_eq!(apply(&mut card, GROUP_MEM).unwrap().refused, GROUP_MEM);
}

#[test]
fn unexpected_value_refuses_only_its_group() {
    let mut card = Card::ours();
    // An SLCG word with a bit outside nvgpu's disable mask and not recorded anywhere.
    card.regs.insert(0x26ac, 0x2_0000);
    let out = apply(&mut card, GROUP_HOST | GROUP_GR).unwrap();
    assert_eq!(out.refused, GROUP_HOST);
    assert_eq!(out.written, GROUP_GR);
    assert!(!card.writes.iter().any(|&(r, _)| r == 0x26ac || r == 0x26a4));
    assert_eq!(card.note(note::REFUSED_AT), Some(0x26ac));
    assert_eq!(card.note(note::REFUSED_VALUE), Some(0x2_0000));
    assert_eq!(card.note(note::RESULT), Some(GROUP_GR | (GROUP_HOST << 8)));
}

#[test]
fn a_sentinel_never_passes() {
    let mut card = Card::ours();
    card.regs.insert(0x504240, 0xbadf_5040);
    let entry = TABLE.iter().find(|e| e.read_at == 0x504240).unwrap();
    assert!(!accepted_before(entry, 0xbadf_5040));
    let out = apply(&mut card, GROUP_GR).unwrap();
    assert_eq!(out.refused, GROUP_GR);
    assert!(card.writes.is_empty());
}

#[test]
fn unknown_bits_and_other_boards_refuse() {
    let mut card = Card::ours();
    assert_eq!(
        apply(&mut card, 0x20).unwrap_err().code,
        refusal::UNKNOWN_BITS
    );
    assert!(card.writes.is_empty());
    let mut card = Card::ours();
    card.regs.insert(PCI_ID, 0x1c82_10de);
    assert_eq!(apply(&mut card, GROUP_GR).unwrap_err().code, refusal::BOARD);
    assert!(card.writes.is_empty());
    assert_eq!(card.note(note::RESULT), Some(0x8002_0000));
}

#[test]
fn pdisp_already_clear_is_not_written() {
    let mut card = Card::ours();
    card.regs.insert(PMC_ENABLE, 0x1fec_f1f1);
    let out = apply(&mut card, GROUP_PDISP).unwrap();
    assert_eq!(out.written, GROUP_PDISP);
    assert!(card.writes.is_empty());
}

#[test]
fn a_word_that_does_not_read_back_is_counted() {
    struct Sticky(Card);
    impl GateIo for Sticky {
        fn read32(&mut self, r: u32) -> Result<u32, i32> {
            self.0.read32(r)
        }
        fn write32(&mut self, r: u32, v: u32) -> Result<(), i32> {
            self.0.write32(r, v)?;
            if r == 0x1c00 {
                self.0.regs.insert(0x1c00, 0);
            }
            Ok(())
        }
        fn note(&mut self, c: u32, v: u32) {
            GateIo::note(&mut self.0, c, v)
        }
    }
    let mut card = Sticky(Card::ours());
    let out = apply(&mut card, GROUP_HOST).unwrap();
    assert_eq!(out.mismatches, 1);
}
