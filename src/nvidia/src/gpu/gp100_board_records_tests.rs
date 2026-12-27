extern crate std;

use super::super::{
    gp100_clk_records::tests::recorded_request,
    gp100_clock_tables::tests as clock_fixture,
    gp100_perf_tables::tests as perf_fixture,
    gp100_vbios_tables::{
        fixture::{self, table, Image},
        Gp100Tables,
    },
    gp100_voltage::tests as voltage_fixture,
    pmu_clk_groups::ClkGroup,
};
use super::*;
use std::vec::Vec;

fn gpio(rows: &[[u8; 5]]) -> Image {
    let mut image = Image::new();
    let rows: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x41, 6, rows.len() as u8, 5, 0, 0], &rows));
    image.gpio(at);
    image
}

fn pins_of(image: &Image) -> Result<[u8; PIN_BYTES], Error> {
    // A byte that is not written shows.
    let mut out = [0xa5; PIN_BYTES];
    pins(&Gp100Rom::new(&image.rom).unwrap(), &mut out).map(|()| out)
}

#[test]
fn gp100_board_records_pins() {
    let image = gpio(&[
        [0x03, 0x04, 0x00, 0x00, 0x4f],
        // Bit 7 of the line and bits 7:5 of the input function do not go into the request.
        [0x80 | 31, 0x09, 0x57, 0xe0 | 0x16, 0x90],
        // Rows that are not in use may name any line, also twice.
        [0x03, 0xff, 0x11, 0x11, 0x11],
        [0x3f, 0xff, 0x11, 0x11, 0x11],
        [0x00, 0x81, 0x01, 0x1f, 0xf0],
    ]);
    let mut wanted = [0; PIN_BYTES];
    wanted[..3].copy_from_slice(&[15, 0x1f, 1]);
    wanted[9..12].copy_from_slice(&[4, 0, 0]);
    wanted[93..].copy_from_slice(&[9, 0x16, 0x57]);
    assert_eq!(pins_of(&image), Ok(wanted));
}

#[test]
fn gp100_board_records_refuse_pins_without_a_line_of_their_own() {
    let first = [0x05, 0x04, 0, 0, 0x4f];
    for line in [0x05, 0x85, 32, 0x3f, 0x40 | 6] {
        let image = gpio(&[first, [line, 0x09, 0, 0, 0]]);
        assert_eq!(pins_of(&image), Err(Error::Record(Table::Gpio, 1)));
    }
    let mut image = gpio(&[first]);
    let at = usize::from(idx::u16(&image.rom, fixture::DCB + 10));
    for (byte, other) in [(0, 0x40), (1, 7), (3, 4)] {
        let old = core::mem::replace(&mut image.rom[at + byte], other);
        assert_eq!(pins_of(&image), Err(Error::Header(Table::Gpio)));
        image.rom[at + byte] = old;
    }
    assert!(pins_of(&image).is_ok());
}

/// The tables of the other tests, but with a voltage as the result of equation 0, which rail 0
/// names as its reliability limit. Equations 0 to 3 have one, 4 is disabled.
fn p100() -> (Image, usize) {
    let mut image = Image::new();
    voltage_fixture::install(&mut image);
    perf_fixture::install(&mut image, 0x10);
    clock_fixture::install(&mut image, 34);
    let vfe = idx::u32(&image.rom, fixture::PERF + 0x20) as usize;
    let output = vfe + 7 + 4 * 0x19 + OUTPUT_TYPE;
    image.rom[output] = OUTPUT_VOLTAGE;
    (image, output)
}

fn limits_of(image: &Image) -> Result<[u8; LIMIT_BYTES], Error> {
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let mut out = [0xa5; LIMIT_BYTES];
    limits(tables.voltage.rails(), &tables.vfe, &mut out).map(|()| out)
}

#[test]
fn gp100_board_records_limits() {
    let mut wanted = [0; LIMIT_BYTES];
    wanted[0] = 0x3f;
    // Reliability, lowest, over-voltage: bytes 4, 9 and 6 of the rail's row.
    for (slot, equation) in [0, 1, 1, 2, 3, 3].into_iter().enumerate() {
        let at = 4 + 32 * slot;
        (wanted[at], wanted[at + 3]) = (equation, 2);
    }
    let (mut image, _) = p100();
    assert_eq!(limits_of(&image).unwrap(), wanted);

    // The order shows only with three different equations.
    let rails = idx::u32(&image.rom, fixture::PERF + 0x68) as usize + 5;
    for (byte, equation) in [(4, 3), (9, 0), (6, 2)] {
        image.rom[rails + byte] = equation;
    }
    let changed = limits_of(&image).unwrap();
    assert_eq!([changed[4], changed[36], changed[68]], [3, 0, 2]);
}

#[test]
fn gp100_board_records_refuse_a_limit_that_is_no_voltage() {
    let (mut image, output) = p100();
    // A frequency, a difference of voltages, no unit.
    for (equation, kind, rail) in [(0, 1, 0), (0, 4, 0), (1, 0, 0), (2, 1, 1), (3, 4, 1)] {
        let at = output + 0x18 * equation;
        image.rom[at] = kind;
        assert_eq!(
            limits_of(&image),
            Err(Error::Reference(Table::VoltRail, rail))
        );
        image.rom[at] = OUTPUT_VOLTAGE;
    }
    assert!(limits_of(&image).is_ok());
}

const REGISTERS: [u32; 9] = [
    0x2164c, 0x21650, 0x21654, 0x21658, 0x2165c, 0x21660, 0x21664, 0x21668, 0x2166c,
];

/// Every register is read twice, and nothing else.
pub struct Card {
    words: [Result<u32, NvStatus>; REGISTERS.len()],
    /// What this register has at its second read.
    again: Option<(usize, u32)>,
    reads: usize,
}

impl RegisterIo for Card {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let (register, second) = (self.reads / 2, self.reads % 2 == 1);
        assert_eq!(offset, REGISTERS[register]);
        self.reads += 1;
        match self.again {
            Some((place, word)) if second && place == register => Ok(word),
            _ => self.words[register],
        }
    }

    fn write32(&mut self, offset: u32, _: u32) -> Result<(), NvStatus> {
        panic!("write to {offset:#x}");
    }
}

/// Made-up words. GPC0 has 1537 / 1024 mV and 400 mV, the others have one field each, one has none,
/// and the SRAM rail's has all.
pub fn card() -> Card {
    let words = [
        2,
        1600 << 14 | 1537,
        0x7ff,
        1 << 11 | 0x3ff,
        1,
        10 << 12,
        1 << 22 | 0x3ff << 12,
        0,
        1 << 22 | 100 << 12 | 1 << 11 | 0x400,
    ];
    Card {
        words: words.map(Ok),
        again: None,
        reads: 0,
    }
}

pub fn card_of_revision(revision: u32) -> Card {
    let mut card = card();
    card.words[0] = Ok(revision);
    card
}

/// The eight sensors in the order of the table.
const IDS: [u8; VINS] = [3, 4, 5, 6, 7, 8, 10, 0];

/// A table with these sensors and two rows that are not in use.
fn with_sensors(revision: u8, ids: &[u8]) -> Image {
    let mut image = Image::new();
    let mut rows: Vec<_> = ids.iter().map(|&id| [1, u8::from(id == 10), id]).collect();
    rows.extend([[0, 0, 0xff]; 2]);
    let rows: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let header = [0x10, 9, 3, rows.len() as u8, revision, 0, 0, 0, 0];
    let at = image.put(&table(&header, &rows));
    image.clock_pointer(0x14, at);
    image
}

fn sensors(image: &Image, card: &mut Card) -> Result<Vec<(u8, u32, u32)>, VinError> {
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let mut vins = VinTable::default();
    vins.parse(&rom).unwrap();
    let mut out = [VinCalibration::default(); VINS];
    VinFuses::read(card)?.calibration(&vins, &mut out)?;
    Ok(out
        .iter()
        .map(|own| (own.id, own.slope, own.intercept))
        .collect())
}

#[test]
fn gp100_board_records_sensors() {
    let wanted = [
        (3, 1500, 400_000),
        // All eleven bits, not only the highest one.
        (4, 1500 + 1999, 400_000),
        (5, 1500 - 999, 400_000),
        // GPC0 has 1500.9 and the difference is 0.9. Each is rounded down by itself.
        (6, 1500, 400_000),
        (7, 1500, 402_500),
        (8, 1500, 144_250),
        (10, 500, 350_000),
        (0, 1500, 400_000),
    ];
    let image = with_sensors(2, &IDS);
    let mut plain = card();
    assert_eq!(sensors(&image, &mut plain).unwrap(), wanted);
    assert_eq!(plain.reads, 2 * REGISTERS.len());

    // Bits that belong to no field change nothing.
    let mut unused = [0x7f80_0000; REGISTERS.len()];
    (unused[0], unused[1]) = (0x7fff_fffc, 0x7000_0000);
    let mut other = card();
    for (word, bits) in other.words.iter_mut().zip(unused) {
        *word = word.map(|word| word | bits);
    }
    assert_eq!(sensors(&image, &mut other).unwrap(), wanted);
}

#[test]
fn gp100_board_records_need_nine_words_that_read_the_same_twice() {
    let image = with_sensors(2, &IDS);
    let lost = NvStatus::INVALID_ARGUMENT;
    for (place, register) in REGISTERS.into_iter().enumerate() {
        let bad = Err(VinError::Register(register));
        for (word, error) in [
            (Err(lost), Err(VinError::Read(lost))),
            (Ok(u32::MAX), bad.clone()),
            (Ok(0xbadf_1100), bad.clone()),
        ] {
            let mut card = card();
            card.words[place] = word;
            assert_eq!(sensors(&image, &mut card), error);
        }
        let mut card = card();
        card.again = Some((place, card.words[place].unwrap() ^ 4));
        assert_eq!(sensors(&image, &mut card), bad);
        assert_eq!(card.reads, 2 * place + 2);
    }
}

#[test]
fn gp100_board_records_refuse_sensors_that_do_not_fit() {
    for (vbios, fuses) in [(2, 0), (2, 1), (2, 3), (6, 2), (0, 2)] {
        let mut card = card();
        card.words[0] = Ok(fuses);
        assert_eq!(
            sensors(&with_sensors(vbios, &IDS), &mut card),
            Err(VinError::Revision)
        );
    }
    assert_eq!(
        sensors(&with_sensors(2, &IDS[1..]), &mut card()),
        Err(VinError::Count(7))
    );
    let mut ids = IDS;
    ids[5] = 9;
    assert_eq!(
        sensors(&with_sensors(2, &ids), &mut card()),
        Err(VinError::Sensor(9))
    );
    // No slope, a slope below 0, an intercept below 0.
    for (place, word, sensor) in [
        (1, 1600 << 14, 3),
        (3, 1 << 11 | 0x7ff, 5),
        (1, 1 << 14 | 1537, 8),
    ] {
        let mut card = card();
        card.words[place] = Ok(word);
        assert_eq!(
            sensors(&with_sensors(2, &IDS), &mut card),
            Err(VinError::Sensor(sensor))
        );
    }
}

/// The words of a file with an address and a value, both hexadecimal, in each line.
struct File(std::collections::BTreeMap<u32, u32>);

impl RegisterIo for File {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.0
            .get(&offset)
            .copied()
            .ok_or(NvStatus::INVALID_ARGUMENT)
    }

    fn write32(&mut self, offset: u32, _: u32) -> Result<(), NvStatus> {
        panic!("write to {offset:#x}");
    }
}

/// CRC-32 of the 196 bytes with the GPIO lines that NVIDIA's driver sent to two P100s, whose VBIOS
/// versions differ.
const PINS_CRC: u32 = 0x5718_78d2;

fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(!0, |crc, byte| {
        (0..8).fold(crc ^ u32::from(*byte), |crc, _| {
            (crc >> 1) ^ (0xedb8_8320 * (crc & 1))
        })
    })
}

/// A private file of one card, named by an environment variable.
pub(in crate::gpu) fn private_file(name: &str) -> Vec<u8> {
    let path = std::env::var_os(name).unwrap_or_else(|| panic!("{name} is not set"));
    std::fs::read(path).unwrap_or_else(|error| panic!("{name}: {error}"))
}

/// The fuses of a file with a register and its word in each line, both hexadecimal.
pub(in crate::gpu) fn private_fuses(name: &str) -> VinFuses {
    let hex = |text: &str| u32::from_str_radix(text.trim_start_matches("0x"), 16).ok();
    let text = std::string::String::from_utf8(private_file(name)).unwrap();
    let words = text.lines().filter_map(|line| {
        let mut words = line.split_whitespace();
        Some((
            hex(words.next()?.trim_end_matches(':'))?,
            hex(words.next()?)?,
        ))
    });
    VinFuses::read(&mut File(words.collect())).unwrap()
}

/// Compares the three with the ones that NVIDIA's driver sent to one card. The files belong to that
/// card and stay private: `GP100_BOARD_ROM` is its raw PROM image, `GP100_STOCK_IMAGE` its replay
/// image, `GP100_FUSES` its fuse registers. A failed test prints no value.
#[test]
#[ignore = "needs the private VBIOS image, recording and fuse words of one Tesla P100"]
fn gp100_board_records_equal_the_recorded_ones() {
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    let image = private_file("GP100_BOARD_ROM");
    let recording = private_file("GP100_STOCK_IMAGE");
    let fuses = private_fuses("GP100_FUSES");
    let rom = Gp100Rom::new(&image).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();

    let mut request = std::vec![0; 196];
    request[0] = GPIO_LINES;
    pins(&rom, (&mut request[1..][..PIN_BYTES]).try_into().unwrap()).unwrap();
    let pins_equal = crc32(&request) == PINS_CRC;

    let mut own = [0; LIMIT_BYTES];
    limits(tables.voltage.rails(), &tables.vfe, &mut own).unwrap();
    let (_, record) = recorded_request(&recording, [2, 0x13, 13]).unwrap();
    let limits_equal = record == own;

    let mut out = [VinCalibration::default(); VINS];
    fuses.calibration(&tables.clocks.vins, &mut out).unwrap();
    let (_, record) = recorded_request(&recording, [1, 0xd, 3]).unwrap();
    let window = ClkGroup::Adc.set_window();
    let rows = record[window.header..].chunks_exact(window.entry);
    let sensors_equal = out
        .iter()
        .zip(rows)
        .filter(|(own, row)| {
            (own.id, own.slope, own.intercept) == (row[4], idx::u32(row, 0x18), idx::u32(row, 0x1c))
        })
        .count();
    assert_eq!(
        (pins_equal, limits_equal, sensors_equal),
        (true, true, VINS)
    );
}
