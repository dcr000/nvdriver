use super::*;
use crate::gp100_signed_gr::tests::{log_lines, Restore};
use nv_rs_core::gpu::{pmu_clk_groups::ClkGroup, registers::RegisterIo};

unsafe extern "C" {
    safe fn fixture_gp100_voltage_curve_set(on: bool);
}

/// A card with nothing but a PROM. Writing a register is an error.
struct Prom {
    image: Vec<u8>,
    /// This word and all behind it do not read.
    ends: usize,
    reads: usize,
    notes: Vec<(u32, u32)>,
}

impl RegisterIo for Prom {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        self.reads += 1;
        let at = (register as usize).wrapping_sub(0x30_0000);
        if at / 4 >= self.ends {
            return Err(NvStatus(0xffff));
        }
        let word = self
            .image
            .get(at..at + 4)
            .map(|word| word.try_into().unwrap());
        Ok(word.map_or(u32::MAX, u32::from_le_bytes))
    }
    fn write32(&mut self, register: u32, _: u32) -> Result<(), NvStatus> {
        panic!("write to {register:#x}")
    }
}

impl Host for Prom {
    fn delay_us(&mut self, _: u32) {}
    fn monotonic_ns(&mut self) -> u64 {
        0
    }
    fn tick(&mut self) {}
    fn note(&mut self, code: u32, value: u32) {
        self.notes.push((code, value));
    }
}

/// One image of 512 bytes with a checksum that fits, and no table.
fn image() -> Vec<u8> {
    let mut image = vec![0; 0x200];
    image[..2].copy_from_slice(&[0x55, 0xaa]);
    image[0x18] = 0x40;
    image[0x40..0x44].copy_from_slice(b"PCIR");
    image[0x50] = 1;
    image[0x55] = 0x80;
    let sum = image.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte));
    image[0x1ff] = 0u8.wrapping_sub(sum);
    image
}

/// The card after its start, which has to come once and without a list, and the log.
fn started(on: bool, image: Vec<u8>, ends: usize) -> (Prom, String) {
    fixture_gp100_voltage_curve_set(on);
    let _restore = Restore(|| fixture_gp100_voltage_curve_set(false));
    log_lines();
    let mut card = Prom {
        image,
        ends,
        reads: 0,
        notes: Vec::new(),
    };
    let mut starts = 0;
    let result = with_list(&mut card, core::ptr::null_mut(), |_, list| {
        assert!(list.is_none());
        starts += 1;
        Err::<(), _>(starts)
    });
    assert_eq!((result, starts), (Err(1), 1));
    (card, log_lines())
}

#[test]
fn gp100_voltage_curve_off_reads_nothing() {
    let (card, log) = started(false, image(), usize::MAX);
    assert_eq!((card.reads, card.notes, log.as_str()), (0, vec![], ""));
}

/// A card whose VBIOS cannot be used starts all the same, and the log says why.
#[test]
fn gp100_voltage_curve_needs_a_vbios_that_fits() {
    let mut damaged = image();
    damaged[0x100] ^= 1;
    for (image, ends, refused, reads) in [
        (image(), 0, Refused::Prom, 1),
        (image(), 0x80, Refused::Prom, 0x81),
        (vec![], usize::MAX, Refused::Checksum, 0x1_0000),
        (vec![0; 0x4_0000], usize::MAX, Refused::Checksum, 0x1_0000),
        (damaged, usize::MAX, Refused::Checksum, 0x1_0000),
        (image(), usize::MAX, Refused::Tables, 0x1_0000),
    ] {
        let (card, log) = started(true, image, ends);
        assert_eq!(card.notes, [(NOTE_REFUSED, refused as u32)], "{refused:?}");
        assert_eq!(card.reads, reads, "{refused:?}");
        assert!(
            log.contains("gp100_voltage_curve") && log.contains("4c4703ac"),
            "{log}"
        );
    }
}

/// Points without a voltage are what a firmware leaves that calculated nothing.
#[test]
fn gp100_voltage_curve_counts_points_with_a_voltage() {
    let mut curve = vec![0; BUFFER_BYTES];
    assert_eq!(points(&curve), 0);
    // Four slots, of which 0, 1 and 3 are in use, and 1 and 2 have a voltage.
    (curve[0], curve[2], curve[4], curve[8]) = (5, ClkGroup::VfPoint as u8, 4, 0b1011);
    for slot in [1, 2] {
        curve[pmu_clk_vf_status::HEADER_BYTES + slot * pmu_clk_vf_status::ENTRY_STRIDE + 0x11] = 1;
    }
    assert_eq!(points(&curve), 1);
}
