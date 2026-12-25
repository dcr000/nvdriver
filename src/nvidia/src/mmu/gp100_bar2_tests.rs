//! Binding of BAR2 on GP100 against a fake card: video memory behind the PRAMIN window, and a BAR2
//! aperture that walks the page tables the code under test has written.
extern crate std;
use super::super::bar2_setup::{unbind_checked, Check, Wait};
use super::*;
use std::collections::BTreeMap;
use std::vec::Vec;

const MEMORY: u64 = 0x3_f7fe_9000;
const INSTANCE: u64 = MEMORY + K4;
/// Virtual mode, `DEBUG_CYA_OFF`, instance block in video memory.
const BIND: u32 = 0xc000_0000 | (INSTANCE >> 12) as u32;
const FOUND_WINDOW: u32 = 0x0100_1234;

#[derive(Default)]
struct Card {
    vram: BTreeMap<u64, u32>,
    window: u32,
    block: u32,
    /// Register writes without the PRAMIN window and what goes through it.
    writes: Vec<(u32, u32)>,
    bar2_stores: usize,
    polls: usize,
    bind_never_ends: bool,
    ignores_bind: bool,
    /// Register writes that still work; the ones after them fail.
    writes_left: Option<usize>,
    /// Turns bits of every word that is read through BAR2.
    bar2_noise: u32,
}
impl Card {
    fn new() -> Self {
        Self {
            window: FOUND_WINDOW,
            ..Self::default()
        }
    }
    fn word(&self, address: u64) -> u32 {
        self.vram.get(&address).copied().unwrap_or(0)
    }
    fn entry(&self, address: u64) -> u64 {
        u64::from(self.word(address)) | u64::from(self.word(address + 4)) << 32
    }
    fn pramin(&self, offset: u32) -> Option<u64> {
        assert_eq!(self.window >> 24 & 3, 0, "not a video memory window");
        (0x70_0000..0x80_0000)
            .contains(&offset)
            .then(|| (u64::from(self.window & 0xff_ffff) << 16) + u64::from(offset - 0x70_0000))
    }
    /// The page table entry of `va`, found from the bind register down.
    fn leaf(&self, va: u64) -> u64 {
        assert_ne!(self.block & 0x8000_0000, 0, "BAR2 is not bound");
        assert_eq!(self.block >> 28 & 3, 0, "not in video memory");
        let instance = u64::from(self.block & 0x0fff_ffff) << 12;
        assert!(va <= self.entry(instance + 0x208), "above the limit");
        let mut table = self.entry(instance + 0x200) & !0xfff;
        for level in 0..4 {
            let half = if level == 3 { 8 } else { 0 };
            let entry = self.entry(table + u64::from(bar2_setup::entry_offset(level, va)) + half);
            assert_eq!(entry & 7, 2, "level {level} has no table in video memory");
            table = entry >> 8 << 12;
        }
        self.entry(table + u64::from(bar2_setup::entry_offset(4, va)))
    }
    fn mapped(&self, offset: u32) -> Option<u64> {
        let entry = self.leaf(u64::from(offset));
        (entry & 7 == 1).then(|| (entry >> 8 << 12) + u64::from(offset & 0xfff))
    }
}
impl Io for Card {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        Ok(match offset {
            0x1700 => self.window,
            0x1710 => u32::from(self.bind_never_ends) << 2,
            0x1714 => self.block,
            0x7_0000 => 0,
            0x10_0c80 => 0x20_8000,
            _ => self.word(self.pramin(offset).expect("a register nobody should read")),
        })
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        if let Some(left) = &mut self.writes_left {
            *left = left.checked_sub(1).ok_or(INVALID_STATE)?;
        }
        match offset {
            0x1700 => {
                self.window = value;
                return Ok(());
            }
            0x1714 if !self.ignores_bind => self.block = value,
            0x1714 | 0x7_0000 | 0x10_0cb8 | 0x10_0cec | 0x10_0cbc => {}
            _ => {
                let address = self.pramin(offset).expect("a register nobody should write");
                assert!((INSTANCE..MEMORY + MEMORY_BYTES).contains(&address));
                self.vram.insert(address, value);
                return Ok(());
            }
        }
        self.writes.push((offset, value));
        Ok(())
    }
    fn bar2_read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let address = self.mapped(offset).expect("a BAR2 read without a mapping");
        Ok(self.word(address) ^ self.bar2_noise)
    }
    fn bar2_write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.bar2_stores += 1;
        let address = self.mapped(offset).expect("a BAR2 write without a mapping");
        self.vram.insert(address, value);
        Ok(())
    }
    fn write_combine_flush(&mut self) {}
    fn timeout_start(&mut self, _wait: Wait) {
        self.polls = 0;
    }
    fn timeout_check(&mut self, _wait: Wait) -> NvStatus {
        self.polls += 1;
        if self.polls > 3 {
            bar2_setup::TIMEOUT
        } else {
            NvStatus::OK
        }
    }
    fn l2_invalidate_evict(&mut self, _flags: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

fn bound() -> (Card, Plan) {
    let mut card = Card::new();
    let plan = plan(&mut card, MEMORY).unwrap();
    bind(&mut card, &plan).unwrap();
    (card, plan)
}

#[test]
fn the_layout_fills_the_memory_it_asks_for() {
    let plan = plan(&mut Card::new(), MEMORY).unwrap();
    assert_eq!(plan.instance_block(), INSTANCE);
    assert_eq!(plan.reserved_end_offset() + K4, MEMORY_BYTES);
    assert_eq!(plan.inputs().verify_page, MEMORY + MEMORY_BYTES - K4);
    assert_eq!(plan.flush_pointer_va(), None);
    assert_eq!(plan.bar2_mapping_bytes(), 16 << 20);
    // Between the test page and the page levels there is room for the largest fault ring.
    assert!(plan.page_levels_va() - K4 > 0x4000 * 32);
}

#[test]
fn bind_writes_the_registers_in_order_and_puts_the_window_back() {
    let (card, plan) = bound();
    let root = plan.page_directory();
    let flush = (0x7_0000, 1);
    let invalidate = [
        (0x10_0cb8, ((root >> 12) as u32) << 4),
        (0x10_0cec, (root >> 40) as u32),
        (0x10_0cbc, 0x8000_0005),
    ];
    let mut expected = std::vec![(0x1714, BIND), flush];
    expected.extend(invalidate); // the page levels are mapped
    expected.push(flush);
    expected.extend(invalidate); // the test page is mapped
    expected.extend([flush, flush, flush]); // words both ways, then the page goes away
    expected.extend(invalidate);
    assert_eq!(card.writes, expected);
    assert_eq!(card.window, FOUND_WINDOW);
}

#[test]
fn a_bound_space_shows_its_own_tables_and_nothing_else() {
    let (card, plan) = bound();
    let first = plan.page_levels_va() as u32;
    for page in 0..plan.level_pages() as u32 {
        let expected = plan.page_directory() + u64::from(page) * K4;
        assert_eq!(card.mapped(first + page * 0x1000), Some(expected));
    }
    for va in (0..first).step_by(0x1000) {
        assert_eq!(card.leaf(u64::from(va)), bar2_setup::SPARSE_PTE, "{va:x}");
    }
    assert_eq!(card.leaf(plan.va_limit()), bar2_setup::SPARSE_PTE);
}

#[test]
fn an_owned_or_unreadable_bar2_is_left_alone() {
    let mut card = Card::new();
    card.block = 0x8000_1234;
    let in_use = Err(Error::Register(NvStatus::STATE_IN_USE));
    assert_eq!(plan(&mut card, MEMORY), in_use);
    card.block = 0xbadf_1100;
    let unreadable = Err(Error::Register(INVALID_STATE));
    assert_eq!(plan(&mut card, MEMORY), unreadable);
    assert!(card.writes.is_empty() && card.vram.is_empty());
}

#[test]
fn a_bind_that_does_not_end_can_be_undone() {
    let mut card = Card::new();
    let plan = plan(&mut card, MEMORY).unwrap();
    card.bind_never_ends = true;
    assert_eq!(bind(&mut card, &plan), Err(Error::Timeout(Wait::Bind)));
    assert_eq!((card.window, card.bar2_stores), (FOUND_WINDOW, 0));
    assert_eq!(unbind_checked(&mut card), Err(Error::Timeout(Wait::Bind)));
    card.bind_never_ends = false;
    assert_eq!(unbind_checked(&mut card), Ok(()));
    assert_eq!(card.block, BIND & 0x7fff_ffff);
}

#[test]
fn an_ignored_bind_stores_nothing_through_bar2() {
    let mut card = Card::new();
    let plan = plan(&mut card, MEMORY).unwrap();
    card.ignores_bind = true;
    let refused = Err(Error::Register(INVALID_STATE));
    assert_eq!(bind(&mut card, &plan), refused);
    assert_eq!((card.window, card.bar2_stores), (FOUND_WINDOW, 0));
}

#[test]
fn a_wrong_word_through_bar2_is_reported() {
    let mut card = Card::new();
    let plan = plan(&mut card, MEMORY).unwrap();
    card.bar2_noise = 1;
    let wrong = Err(Error::Verify(Check::PraminToBar2(0)));
    assert_eq!(bind(&mut card, &plan), wrong);
    assert_eq!(card.window, FOUND_WINDOW);
}

const RING: u64 = 0x12_3456_7000;
const RING_BYTES: u64 = 0x24000;

#[test]
fn system_memory_is_mapped_behind_what_the_cpu_maps() {
    let (mut card, plan) = bound();
    let before = card.vram.clone();
    card.writes.clear();
    let va = map_sysmem(&mut card, &plan, RING, RING_BYTES).unwrap();
    assert_eq!(va, plan.bar2_mapping_bytes());
    for offset in (0..RING_BYTES).step_by(K4 as usize) {
        // Valid, coherent system memory, volatile, and neither read-only nor privileged.
        let expected = (RING + offset) >> 12 << 8 | 0xd;
        assert_eq!(card.leaf(va + offset), expected, "{offset:x}");
    }
    for outside in [va - K4, va + RING_BYTES, plan.va_limit()] {
        assert_eq!(card.leaf(outside), bar2_setup::SPARSE_PTE, "{outside:x}");
    }
    // The GPU reads the entries again before anybody uses them, and the window is back.
    let root = plan.page_directory();
    let refresh = [
        (0x7_0000, 1),
        (0x10_0cb8, ((root >> 12) as u32) << 4),
        (0x10_0cec, (root >> 40) as u32),
        (0x10_0cbc, 0x8000_0005),
    ];
    assert_eq!(card.writes, refresh);
    assert_eq!(card.window, FOUND_WINDOW);

    card.writes.clear();
    unmap_sysmem(&mut card, &plan, RING_BYTES).unwrap();
    assert!(card.vram == before, "an entry is left");
    assert_eq!(card.writes, refresh);
    assert_eq!(card.window, FOUND_WINDOW);
}

#[test]
fn a_mapping_that_does_not_fit_is_refused() {
    let (mut card, plan) = bound();
    let before = card.vram.clone();
    let room = plan.va_limit() + 1 - plan.bar2_mapping_bytes();
    let odd_address = (RING + 0x800, K4);
    for (address, bytes) in [(RING, 0), (RING, 0x800), (RING, room + K4), odd_address] {
        assert!(map_sysmem(&mut card, &plan, address, bytes).is_err());
        assert!(card.vram == before, "{address:x} {bytes:x}");
        assert_eq!(card.window, FOUND_WINDOW);
    }
    assert!(map_sysmem(&mut card, &plan, RING, room).is_ok());
}

#[test]
fn a_mapping_that_stops_halfway_can_be_undone() {
    let (mut card, plan) = bound();
    let before = card.vram.clone();
    card.writes_left = Some(11);
    let failed = Err(Error::Register(INVALID_STATE));
    assert_eq!(map_sysmem(&mut card, &plan, RING, RING_BYTES), failed);
    assert_ne!(card.leaf(plan.bar2_mapping_bytes()), bar2_setup::SPARSE_PTE);
    card.writes_left = None;
    unmap_sysmem(&mut card, &plan, RING_BYTES).unwrap();
    assert!(card.vram == before, "an entry is left");
}
