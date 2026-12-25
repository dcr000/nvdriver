//! Synthetic boards for the unit tests, and an ignored comparison with a recording of NVIDIA's
//! driver on a real card.

extern crate std;

use super::*;
use crate::gpu::{
    gp100_clock_tables, gp100_perf_tables,
    gp100_vbios_tables::fixture::{table, Image, PERF},
    gp100_voltage,
};
use std::{eprintln, string::String, vec, vec::Vec};

// Pointers of BIT `P` to the tables that the tests change.
const POWER: usize = 0x40;
const DEVICES: usize = 0x6c;
const RAILS: usize = 0x68;
const POLICIES: usize = 0x70;
const SENSORS: usize = 0x14;
const CHANNELS: usize = 0x48;

/// A board with the shape of a P100, seven VID lines, and other numbers.
fn board() -> Image {
    let mut image = Image::new();
    gp100_voltage::tests::install(&mut image);
    gp100_clock_tables::tests::install(&mut image, 34);
    gp100_perf_tables::tests::install(&mut image, 0x10);
    vid_lines(&mut image, 7);
    // Rail 0 names row 0 and rail 1 row 1. Row 2 is not in use.
    let mut row = [0u8; 25];
    row[0] = 5;
    let at = image.put(&table(&[0x20, 4, 25, 3], &[&row, &row, &[0; 25]]));
    image.perf_pointer(POWER, at);
    image
}

fn vid_lines(image: &mut Image, count: usize) {
    let functions = [0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75];
    let lines = functions.iter().zip(10..).take(count);
    let rows: Vec<[u8; 5]> = lines.map(|(&f, line)| [line, f, 0, 0, 0x4f]).collect();
    let rows: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x41, 6, count as u8, 5, 0, 0], &rows));
    image.gpio(at);
}

/// The table behind a pointer of BIT `P`.
fn table_at(image: &mut Image, pointer: usize) -> &mut [u8] {
    let at = le::u32(&image.rom, PERF + pointer) as usize;
    &mut image.rom[at..]
}

/// All five groups of a ROM.
fn build(rom: &[u8]) -> Result<Vec<Vec<u8>>, Refused> {
    let rom = Gp100Rom::new(rom).expect("no BIT table");
    let tables = Gp100Tables::from_rom(&rom).expect("the parsers refuse this ROM");
    let records = VoltRecords::from_tables(&rom, &tables)?;
    let groups = Group::ALL.map(|group| {
        // What was in the buffer does not matter.
        let mut out = vec![0xa5; group.region().size as usize];
        records.fill(group, &mut out).map(|()| out)
    });
    groups.into_iter().collect()
}

/// What `build` says after a change of the table behind a pointer.
fn refused(pointer: usize, change: impl Fn(&mut [u8])) -> Option<Refused> {
    let mut image = board();
    change(table_at(&mut image, pointer));
    build(&image.rom).err()
}

/// A group in which only these bytes are not zero.
fn expected(group: Group, fields: &[(usize, &[u8])]) -> Vec<u8> {
    let mut out = vec![0; group.region().size as usize];
    for &(at, bytes) in fields {
        out[at..at + bytes.len()].copy_from_slice(bytes);
    }
    out
}

fn assert_group(group: Group, fields: &[(usize, &[u8])]) {
    let built = &build(&board().rom).unwrap()[group as usize];
    let expected = expected(group, fields);
    let differs = built.iter().zip(&expected).position(|(a, b)| a != b);
    assert_eq!(differs, None, "{group:?}: first other byte");
    assert_eq!(built.len(), expected.len());
}

fn words(words: &[i32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

#[test]
fn gp100_volt_records_regions() {
    let regions = Group::ALL.map(|group| {
        let region = group.region();
        (region.unit, region.class, region.offset, region.size)
    });
    assert_eq!(
        regions,
        [
            (0x0e, 0x13, 0x1e_4b50, 0x810),
            (0x0e, 0x12, 0x1e_5770, 0xa20),
            (0x0e, 0x14, 0x1e_5360, 0x410),
            (0x14, 0x22, 0x3_c4b0, 0x410),
            (0x14, 0x23, 0x3_94b0, 0x3000),
        ]
    );
}

#[test]
fn gp100_volt_records_devices() {
    let logic = words(&[128, 487_500, 1_200_000, 6_250]);
    let sram = words(&[
        128, 300_000, 1_300_000, 6_250, 0, 160, 300_000, 1_000_000, 5,
    ]);
    assert_group(
        Group::VoltDevices,
        &[
            (0x00, &[1, 0xff, 0x13, 0, 2, 0, 0, 0, 0b11]),
            // LOGIC: seven GPIO lines. Its type (+0x10) is not known.
            (0x18, &logic),
            (0x2c, &words(&[1_200_000, -6_250])),
            (0x34, &[10, 11, 12, 13, 14, 15, 16, 0xff, 0x7f]),
            // SRAM: a PWM.
            (0x50, &[3]),
            (0x58, &sram),
            (0x7c, &[0xff]),
            (0x80, &[0xff; 4]),
        ],
    );
}

#[test]
fn gp100_volt_records_rails() {
    // Domains 0, 1, 2, 4, 5 and 8 are not fixed.
    let clocks = [0x37, 0x01];
    assert_group(
        Group::VoltRails,
        &[
            (0x00, &[1, 0xff, 0x12, 0, 2, 0, 0, 0, 0b11, 0, 0, 0, 1]),
            (0x10, &[0b11]),
            (0x20, &[2]),
            (0x26, &[0, 0, 0xff, 0xff, 1, 0, 1, 0, 0xff, 0xff]),
            (0x30, &[0, 0, 0xff, 0xff]),
            (0x38, &[0b01]),
            (0x3c, &clocks),
            (0x5d, &[1]),
            (0x66, &[0xff; 4]),
            (0x70, &[2]),
            (0x76, &[2, 0, 0xff, 0xff, 3, 0, 3, 0, 0xff, 0xff]),
            (0x80, &[1, 1, 0xff, 0xff]),
            (0x88, &[0b10]),
            (0x8c, &clocks),
            (0xad, &[2]),
            (0xb6, &[0xff; 4]),
        ],
    );
}

#[test]
fn gp100_volt_records_policy() {
    assert_group(
        Group::VoltPolicies,
        &[
            (0x00, &[1, 0xff, 0x14, 0, 1, 0, 0, 0, 1]),
            (0x10, &[2]),
            (0x16, &[0, 1, 0, 0, 1, 0]),
            (0x24, &[0x80, 0]),
        ],
    );
}

#[test]
fn gp100_volt_records_temperature() {
    assert_group(
        Group::ThermDevices,
        &[(0x00, &[1, 1, 0x22, 0, 1, 0, 0, 0, 1]), (0x10, &[1])],
    );
    let scale = [1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1];
    assert_group(
        Group::ThermChannels,
        &[
            (0x00, &[2, 1, 0x23, 0, 2, 0, 0, 0, 0b11]),
            (0x30, &scale),
            (0x3c, &words(&[-40 * 256, 135 * 256])),
            (0x60, &scale),
            (0x6c, &words(&[-256 * 256, 256 * 256 - 8])),
            (0x7c, &[1]),
            (0x85, &[1]),
        ],
    );
}

/// A regulator is found by its domain and not by its place in the table.
#[test]
fn gp100_volt_records_follow_the_domain() {
    let mut image = board();
    let devices = &mut table_at(&mut image, DEVICES)[4..52];
    devices.rotate_left(24);
    let groups = build(&image.rom).unwrap();
    let (devices, rails) = (&groups[0], &groups[1]);
    assert_eq!((devices[0x10], devices[0x50]), (3, DEVICE_TYPE_INVALID));
    assert_eq!((rails[0x31], rails[0x38], rails[0x5d]), (1, 0b10, 1));
    assert_eq!((rails[0x81], rails[0x88], rails[0xad]), (0, 0b01, 2));
}

/// No voltage in the records is above the maximum of its regulator in the VBIOS.
#[test]
fn gp100_volt_records_stay_below_the_vbios_maximum() {
    let devices = &build(&board().rom).unwrap()[0];
    let word = |at| le::u32(devices, at);
    assert!(word(0x2c) <= 1_200_000 && word(0x20) == 1_200_000);
    assert!(word(0x70) + word(0x74) <= 1_300_000 && word(0x60) == 1_300_000);

    // The first code would give 6.25 mV more than the maximum.
    let too_high = |t: &mut [u8]| t[4 + 16..4 + 19].copy_from_slice(&[0xea, 0x67, 0x12]);
    assert_eq!(refused(DEVICES, too_high), Some(Refused::Regulator(0)));
}

#[test]
fn gp100_volt_records_refuse_other_regulators() {
    // LOGIC with a step up, a step of 0, and steps that end below 0 V.
    for scale in [[0x6a, 0x18, 0], [0; 3], [0, 0, 0xff]] {
        let change = |t: &mut [u8]| t[4 + 20..4 + 23].copy_from_slice(&scale);
        assert_eq!(refused(DEVICES, change), Some(Refused::Regulator(0)));
    }
    // The two kinds of regulator exchanged.
    let exchange = |t: &mut [u8]| (t[4 + 1], t[28 + 1]) = (1, 0);
    assert_eq!(refused(DEVICES, exchange), Some(Refused::Regulator(0)));
    // SRAM with a step that is not a whole number of microvolts.
    let uneven = |t: &mut [u8]| t[28 + 20] -= 1;
    assert_eq!(refused(DEVICES, uneven), Some(Refused::Regulator(1)));
}

#[test]
fn gp100_volt_records_refuse_other_vid_lines() {
    // The device names seven lines.
    let mask = |t: &mut [u8]| t[4 + 4] = 0x3f;
    assert_eq!(refused(DEVICES, mask), Some(Refused::VidLines));
    let mut image = board();
    vid_lines(&mut image, 6);
    assert_eq!(build(&image.rom).err(), Some(Refused::VidLines));
    // Six lines in both tables are a board like any other.
    table_at(&mut image, DEVICES)[4 + 4] = 0x3f;
    let devices = &build(&image.rom).unwrap()[0];
    assert_eq!(devices[0x34 + 6..0x3d], [0xff, 0xff, 0x3f]);
    // None at all.
    vid_lines(&mut image, 0);
    table_at(&mut image, DEVICES)[4 + 4] = 0;
    assert_eq!(build(&image.rom).err(), Some(Refused::VidLines));
}

#[test]
fn gp100_volt_records_refuse_missing_power_equations() {
    let table = Table::PowerEquations;
    let missing = |rail| Some(Refused::PowerEquations(Error::Reference(table, rail)));
    // Rail 1 names the row that is not in use, a row after the last, and the last there can be.
    for index in [2, 3, 0xfe] {
        let change = |t: &mut [u8]| t[5 + 11 + 7] = index;
        assert_eq!(refused(RAILS, change), missing(1));
    }
    assert_eq!(refused(POWER, |t| t[4] = 0), missing(0));
    // Header, entry size and count that are not known.
    for (at, value) in [(1, 3), (2, 24), (3, 0), (3, 33)] {
        let error = Refused::PowerEquations(Error::Header(table));
        assert_eq!(refused(POWER, |t| t[at] = value), Some(error));
    }
    let mut image = board();
    image.perf_pointer(POWER, 0);
    let error = Refused::PowerEquations(Error::NullPointer(table));
    assert_eq!(build(&image.rom).err(), Some(error));
}

#[test]
fn gp100_volt_records_refuse_a_policy_without_equations() {
    for at in [5 + 3, 5 + 4] {
        let change = |t: &mut [u8]| t[at] = 0xff;
        assert_eq!(refused(POLICIES, change), Some(Refused::Policy));
    }
}

#[test]
fn gp100_volt_records_refuse_other_sensors() {
    // Bytes whose meaning is not known, and a second GPU sensor.
    for (at, value, row) in [(5, 1, 0), (6, 1, 0), (7, 1, 1)] {
        let change = |t: &mut [u8]| t[at] = value;
        assert_eq!(refused(SENSORS, change), Some(Refused::ThermDevice(row)));
    }
    // A type that is not the provider, a provider without a known range, other flags.
    let row = 9 + 5;
    for values in [[1, 2, 1], [4, 4, 1], [1, 1, 0], [1, 1, 3]] {
        let change = |t: &mut [u8]| t[row + 2..row + 5].copy_from_slice(&values);
        assert_eq!(refused(CHANNELS, change), Some(Refused::ThermChannel(1)));
    }
}

#[test]
fn gp100_volt_records_need_the_exact_buffer() {
    let image = board();
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = VoltRecords::from_tables(&rom, &tables).unwrap();
    for group in Group::ALL {
        let size = group.region().size as usize;
        for size in [0, size - 1, size + 1] {
            let mut out = vec![0xa5; size];
            assert_eq!(records.fill(group, &mut out), Err(Refused::Size));
            assert!(out.iter().all(|&byte| byte == 0xa5));
        }
    }
}

/// The regulators are refused as long as a type is missing in them. The other groups are written.
#[test]
fn gp100_volt_records_refuse_a_regulator_without_a_type() {
    let image = board();
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = VoltRecords::from_tables(&rom, &tables).unwrap();
    for (group, built) in Group::ALL.into_iter().zip(build(&image.rom).unwrap()) {
        let mut out = vec![0xa5; built.len()];
        let result = records.write(group, &mut out);
        if group == Group::VoltDevices {
            assert_eq!(result, Err(Refused::RegulatorType));
            assert!(out.iter().all(|&byte| byte == 0xa5));
        } else {
            assert_eq!((result, out), (Ok(()), built));
        }
    }
}

/// The member of a group in a recording: `GP1RPLY1` or `GP1RPLY2`, number of records and length of
/// the file, then the records. A record is a header of 20 bytes (index of the request, kind, unit,
/// class, then offset, size, CRC-32 and length of the data) and the data. The rest is zero.
fn recorded(file: &[u8], group: Group) -> Vec<u8> {
    let word = |at: usize| u32::from_le_bytes(file[at..at + 4].try_into().unwrap());
    assert!(matches!(&file[..8], b"GP1RPLY1" | b"GP1RPLY2"), "file type");
    assert_eq!(word(12) as usize, file.len(), "length of the file");
    let region = group.region();
    let mut at = 16;
    for _ in 0..word(8) {
        let (header, size, used) = (&file[at..at + 4], word(at + 8), word(at + 16) as usize);
        let data = &file[at + 20..at + 20 + used];
        if header[1..] == [1, region.unit, region.class] && word(at + 4) == region.offset {
            assert_eq!(size, region.size, "{group:?}: size");
            let mut member = data.to_vec();
            member.resize(size as usize, 0);
            assert_eq!(crc32(&member), word(at + 12), "{group:?}: checksum");
            return member;
        }
        at += 20 + used;
    }
    panic!("{group:?} is not in the recording");
}

fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(!0, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte), |crc, _| {
            (crc >> 1) ^ ((crc & 1) * 0xedb8_8320)
        })
    })
}

/// Offsets at which two groups differ.
fn differences(built: &[u8], stock: &[u8]) -> Vec<usize> {
    assert_eq!(built.len(), stock.len());
    (0..built.len())
        .filter(|&at| built[at] != stock[at])
        .collect()
}

#[test]
fn gp100_volt_records_recording_reader() {
    let group = Group::VoltPolicies;
    let mut member = vec![0; group.region().size as usize];
    member[..4].copy_from_slice(&[1, 0xff, 0x14, 0]);
    let mut file = b"GP1RPLY1".to_vec();
    file.extend(words(&[2, 16 + 24 + 24]));
    for (kind, crc) in [(2, 0), (1, crc32(&member))] {
        file.extend([19, kind, 0x0e, 0x14]);
        file.extend(words(&[0x1e_5360, 0x410, crc as i32, 4]));
        file.extend(&member[..4]);
    }
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    assert_eq!(recorded(&file, group), member);
    member[7] = 1;
    assert_eq!(differences(&member, &recorded(&file, group)), [7]);
}

/// The bytes in which a card's own records differ from its recording, for two cards: the offset, and
/// whether the two recordings have the same byte there.
fn unexplained(built: [&[u8]; 2], stock: [&[u8]; 2]) -> Vec<(usize, bool)> {
    let mut offsets = differences(built[0], stock[0]);
    offsets.extend(differences(built[1], stock[1]));
    offsets.sort_unstable();
    offsets.dedup();
    let same = |at: usize| stock[0][at] == stock[1][at];
    offsets.into_iter().map(|at| (at, same(at))).collect()
}

/// The version byte of the power equation table, which `check_power_equations` does not check.
fn power_equations_version(rom: &[u8]) -> u8 {
    let rom = Gp100Rom::new(rom).expect("no BIT table");
    rom.perf_table(Table::PowerEquations, POWER_EQUATIONS_POINTER)
        .expect("no power equation table")[0]
}

#[test]
fn gp100_volt_records_two_card_helpers() {
    // Byte 0 is right on both cards. 1 is missing on both, 2 on one, 3 is another one on each.
    let found = unexplained(
        [&[7, 0, 0, 0], &[8, 0, 0, 0]],
        [&[7, 5, 0, 1], &[8, 5, 6, 2]],
    );
    assert_eq!(found, [(1, true), (2, false), (3, false)]);
    assert_eq!(power_equations_version(&board().rom), 0x20);
}

/// A private file: the environment variable has its path.
fn private_file(name: &str) -> Vec<u8> {
    let path = std::env::var_os(name).unwrap_or_else(|| panic!("{name} is not set"));
    std::fs::read(path).unwrap_or_else(|error| panic!("{name}: {}", error.kind()))
}

/// Says of each byte that differs from a recording whether two recordings agree on it. A byte that
/// they do not agree on is no constant. One that they agree on can be a value that is missing here.
///
/// The files are those of `gp100_volt_records_match_recording`, for the second card with `_2` after
/// the name. The output has no value of a card, but for the version byte of the power equation table.
/// With `GP100_SHOW_REGULATOR_TYPE` set it also has the type number of the GPIO regulator.
#[test]
#[ignore = "needs the VBIOS images and the recordings of two real cards"]
fn gp100_volt_records_compare_two_cards() {
    let roms = ["GP100_BOARD_ROM", "GP100_BOARD_ROM_2"].map(private_file);
    let recordings = ["GP100_STOCK_IMAGE", "GP100_STOCK_IMAGE_2"].map(private_file);
    assert!(recordings[0] != recordings[1], "twice the same recording");
    let built = [0, 1].map(|card: usize| build(&roms[card]).expect("the records are refused"));
    let word = |same| if same { "same" } else { "different" };

    for (index, group) in Group::ALL.into_iter().enumerate() {
        let stock = [0, 1].map(|card: usize| recorded(&recordings[card], group));
        let found = unexplained([&built[0][index], &built[1][index]], [&stock[0], &stock[1]]);
        if found.is_empty() {
            eprintln!("{group:?}: equal on both");
        }
        for (at, same) in found {
            eprintln!("{group:?} +{at:#x}: {}", word(same));
        }
    }

    let sensors = [0, 1].map(|card: usize| {
        let rom = Gp100Rom::new(&roms[card]).unwrap();
        Gp100Tables::from_rom(&rom)
            .unwrap()
            .thermal
            .devices()
            .to_vec()
    });
    let same = sensors[0] == sensors[1];
    eprintln!("sensor table in the VBIOS: {}", word(same));

    let versions = [0, 1].map(|card: usize| power_equations_version(&roms[card]));
    let same = versions[0] == versions[1];
    let answer = if same { "yes" } else { "no" };
    eprintln!("power equation table: version byte is the same on both cards: {answer}");
    if same {
        eprintln!("power equation table: version {:#04x}", versions[0]);
    }

    if std::env::var_os("GP100_SHOW_REGULATOR_TYPE").is_some() {
        for card in [0, 1] {
            let rom = Gp100Rom::new(&roms[card]).unwrap();
            let tables = Gp100Tables::from_rom(&rom).unwrap();
            let logic = VoltRecords::from_tables(&rom, &tables).unwrap().logic.index;
            let row = 0x10 + 0x40 * usize::from(logic);
            let stock = recorded(&recordings[card], Group::VoltDevices);
            eprintln!("GPIO regulator, card {}: type {}", card + 1, stock[row]);
        }
    }
}

/// Compares every byte with what NVIDIA's driver sent to the same card. Both files stay private: the
/// output has group, offset and "equal" or "not equal", and no value.
///
/// `GP100_BOARD_ROM`: the VBIOS image of the card. `GP100_STOCK_IMAGE`: its recording, see `recorded`.
#[test]
#[ignore = "needs the VBIOS and a recording of a real card"]
fn gp100_volt_records_match_recording() {
    let built = build(&private_file("GP100_BOARD_ROM")).expect("the records are refused");
    let recording = private_file("GP100_STOCK_IMAGE");
    let mut different = 0;
    for (group, built) in Group::ALL.into_iter().zip(&built) {
        let offsets = differences(built, &recorded(&recording, group));
        different += offsets.len();
        let result = if offsets.is_empty() {
            String::from("equal")
        } else {
            let offsets: Vec<String> = offsets.iter().map(|at| std::format!("+{at:#x}")).collect();
            std::format!("not equal at {}", offsets.join(" "))
        };
        eprintln!("{group:?}: {result}");
    }
    assert_eq!(different, 0, "bytes that are not equal");
}
