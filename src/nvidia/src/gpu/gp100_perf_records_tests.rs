extern crate std;

use super::super::{
    gp100_clock_tables::tests as clock_fixture,
    gp100_perf_tables::{tests as perf_fixture, EQU_QUADRATIC, VAR_VOLTAGE},
    gp100_vbios_tables::fixture::{self, table, Image},
    gp100_voltage::tests as voltage_fixture,
};
use super::*;
use std::{format, string::String, vec, vec::Vec};

/// Pointers in BIT `P`, and where the rows start.
const PSTATES: usize = 0x00;
const VFE: usize = 0x20;
const VIRTUAL: usize = 0x38;
const PSTATE_ROW: usize = 10;
const VARIABLE_ROW: usize = 7;
const VIRTUAL_ROW: usize = 0x10;
const VIRTUAL_BYTES: usize = 1 + 4 * DOMAIN_COUNT;

/// Address of the table that BIT `P` points to at `pointer`.
fn address(image: &Image, pointer: usize) -> usize {
    idx::u32(&image.rom, fixture::PERF + pointer) as usize
}

/// Virtual P-states with one row for each of `levels`. Header bytes 6, 7, 8 and 11 are `named`. Word `d`
/// of row `r` has the clocks `clocks(r, d)`.
pub fn install_virtual_pstates(image: &mut Image, named: [u8; 4], levels: &[u8]) {
    let mut header = vec![0x20, 0x10, 1, levels.len() as u8, 4, DOMAIN_COUNT as u8];
    header.resize(0x10, 0xff);
    for (at, row) in NAMED.into_iter().zip(named) {
        header[at] = row;
    }
    let rows: Vec<Vec<u8>> = levels
        .iter()
        .enumerate()
        .map(|(index, &level)| {
            let mut row = vec![level];
            for domain in 0..DOMAIN_COUNT {
                let (high, low) = clocks(index, domain);
                row.extend_from_slice(&(low << 14 | high).to_le_bytes());
            }
            row
        })
        .collect();
    let rows: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&header, &rows));
    image.perf_pointer(VIRTUAL, at);
}

/// Made-up clocks (high, low) that need all 12 bits. Domain 3 has none.
fn clocks(row: usize, domain: usize) -> (u32, u32) {
    match domain {
        3 => (0, 0),
        _ => (0xc01 + 16 * row as u32, 0x802 + domain as u32),
    }
}

/// A synthetic P100 image: P0 in the last of three rows, three virtual P-states and an unused row, four
/// VFE variables (fuse, temperature, voltage, product) and five equations, the last one unused.
fn p100() -> Image {
    let mut image = Image::new();
    voltage_fixture::install(&mut image);
    perf_fixture::install(&mut image, 0x10);
    clock_fixture::install(&mut image, 34);
    install_virtual_pstates(&mut image, [2, 1, 0, 0xff], &[15, 15, 15, 0xff]);
    let fuse = address(&image, VFE) + VARIABLE_ROW;
    // Signed, with a default value and a scale.
    image.rom[fuse + 12] = 2;
    image.rom[fuse + 13..fuse + 15].copy_from_slice(&[0x34, 0x12]);
    image.rom[fuse + 17..fuse + 21].copy_from_slice(&[0x44, 0x33, 0x22, 0x11]);
    image
}

/// `p100` with `more` equations in place of the unused one: all read the voltage, but the last one the
/// temperature.
fn with_equations(more: usize) -> Image {
    let mut image = p100();
    let at = address(&image, VFE);
    let mut vfe = image.rom[at..at + VARIABLE_ROW + 4 * 0x19 + 4 * 0x18].to_vec();
    vfe[5] = (4 + more) as u8;
    for left in (0..more).rev() {
        let mut row = [0; 0x18];
        row[..3].copy_from_slice(&[EQU_QUADRATIC, if left == 0 { 1 } else { 2 }, 0xff]);
        vfe.extend_from_slice(&row);
    }
    let at = image.put(&vfe);
    image.perf_pointer(VFE, at);
    image
}

fn with<R>(image: &Image, check: impl FnOnce(Result<PerfRecords<'_>, Refused>) -> R) -> R {
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = PerfRecords::new(&rom, &tables);
    check(records)
}

/// The record of `group`. The output starts dirty, so a byte that is not written shows.
fn record(image: &Image, group: PerfGroup) -> Vec<u8> {
    let mut out = vec![0xa5; group.window().region as usize];
    with(image, |records| records.unwrap().write(group, &mut out)).unwrap();
    out
}

/// Length of the header and of a row.
fn layout(group: PerfGroup) -> (usize, usize) {
    match group {
        PerfGroup::Pstates => (0x10, 0x420),
        PerfGroup::VirtualPstates => (0x40, 0x110),
        PerfGroup::VfeVariables => (0x30, 0x1e0),
        PerfGroup::VfeEquations => (0x110, 0x90),
    }
}

fn row(record: &[u8], group: PerfGroup, index: usize) -> &[u8] {
    let (header, entry) = layout(group);
    &record[header + index * entry..][..entry]
}

fn words(bytes: &[u8], at: &[usize]) -> Vec<u32> {
    at.iter().map(|&at| idx::u32(bytes, at)).collect()
}

/// The offsets of the bytes that are not zero.
fn used(bytes: &[u8]) -> Vec<usize> {
    (0..bytes.len()).filter(|&at| bytes[at] != 0).collect()
}

#[test]
fn gp100_perf_records_pstates() {
    let group = PerfGroup::Pstates;
    let image = p100();
    let out = record(&image, group);
    // Row 2 is the only one. Two rails.
    assert_eq!(words(&out, &[0, 4, 8]), [0x001c_0401, 3, 0b100]);
    assert_eq!(out[0x0c..0x10], [DOMAIN_COUNT as u8, 2, 2, 0]);
    assert_eq!(used(row(&out, group, 0)), []);
    assert_eq!(used(row(&out, group, 1)), []);
    let p0 = row(&out, group, 2);
    assert_eq!(words(p0, &[0, 4, 8, 0x0c, 0x10]), [3, 1, 0x80, 1, 0]);
    // kHz, but the last domain is a PCIe generation.
    for domain in 0..DOMAIN_COUNT {
        let unit = if domain == DOMAIN_COUNT - 1 { 1 } else { 1000 };
        let at = 0x14 + 12 * domain;
        assert_eq!(
            words(p0, &[at, at + 4, at + 8]),
            [1328 * unit, 664 * unit, 1328 * unit]
        );
    }
    assert!(p0[0x14 + 12 * DOMAIN_COUNT..].iter().all(|&byte| byte == 0));
}

#[test]
fn gp100_perf_records_virtual_pstates() {
    let group = PerfGroup::VirtualPstates;
    let out = record(&p100(), group);
    // The unused fourth row has no object, but the header byte at +0x38 counts it.
    assert_eq!(words(&out, &[0, 4, 8, 0x0c]), [0x001b_0302, 3, 0b111, 0]);
    let mut slots = [0x28; 16];
    (slots[0], slots[1], slots[2], slots[3], slots[9], slots[15]) = (0, 2, 1, 2, 2, 0xff);
    assert_eq!(out[0x28..0x38], slots);
    assert_eq!(words(&out, &[0x38, 0x3c]), [4, 0]);
    for index in 0..3 {
        let entry = row(&out, group, index);
        assert_eq!(words(entry, &[0, 4, 8]), [3, 0, 0x3f7]);
        for domain in 0..DOMAIN_COUNT {
            let (high, low) = clocks(index, domain);
            let at = 0x0c + 8 * domain;
            assert_eq!(
                words(entry, &[at, at + 4]),
                [low << 16 | high, high << 16 | high]
            );
        }
    }
    assert!(out[0x40 + 3 * 0x110..].iter().all(|&byte| byte == 0));
}

#[test]
fn gp100_perf_records_vfe_variables() {
    let group = PerfGroup::VfeVariables;
    let out = record(&with_equations(66), group);
    assert_eq!(words(&out, &[0, 4, 8, 0x28]), [0x0019_ff02, 4, 0b1111, 200]);
    let at = [0x00, 0x0c, 0x2c, 0x30, 0x34, 0x38];
    // The fuse goes into variable 3 and equations 0, 2 and 3. The bits of a field are its last and first.
    let fuse = row(&out, group, 0);
    assert_eq!(words(fuse, &at), [7, 0b1001, 0b1101, 0, 0, 0]);
    assert_eq!(
        words(fuse, &[0x144, 0x148, 0x14c, 0x150, 0x154, 0x158, 0x15c]),
        [1, 0x1234, 0x0100_0101, 0, 0x1122_3344, 0, 0x0807]
    );
    assert_eq!(
        words(fuse, &[0x160, 0x164, 0x168, 0x16c]),
        [1, 1, 0x0b00, 0x2_1650]
    );
    assert_eq!(
        words(fuse, &[0x1a0, 0x1a4, 0x1a8, 0x1ac]),
        [1, 1, 0x0200, 0x2_1654]
    );
    // The temperature goes into equations 3 and 69.
    let temperature = row(&out, group, 1);
    assert_eq!(words(temperature, &at), [8, 0b10, 1 << 3, 0, 1 << 5, 0]);
    assert_eq!(
        words(temperature, &[0x13c, 0x140, 0x144, 0x148, 0x14c]),
        [0, 0x800, 0x800, 0, 0x9600]
    );
    // The voltage goes into variable 3, equations 0, 2 and 3 and the others that were added.
    let voltage = row(&out, group, 2);
    assert_eq!(
        words(voltage, &at),
        [9, 0b1100, 0xffff_fffd, u32::MAX, 0x1f, 0]
    );
    let product = row(&out, group, 3);
    assert_eq!(words(product, &[0, 0x0c, 0x130]), [2, 0, 0x0200]);
    assert!(out[0x30 + 4 * 0x1e0..].iter().all(|&byte| byte == 0));
}

#[test]
fn gp100_perf_records_vfe_equations() {
    let group = PerfGroup::VfeEquations;
    // The last row is unused. Row 1 has a type that is counted, but not sent.
    let out = record(&p100(), group);
    assert_eq!(words(&out, &[0, 4, 8, 0x0c]), [0x001a_ff05, 4, 0b1101, 0]);
    assert_eq!(used(row(&out, group, 1)), []);
    assert_eq!(words(row(&out, group, 0), &[0, 4, 8]), [3, 0xffff_0003, 1]);
    let lowest = row(&out, group, 2);
    assert_eq!(words(lowest, &[0, 4, 8]), [2, 0xffff_0000, 2]);
    assert_eq!(words(lowest, &[0x18, 0x1c]), [0, 1]);
    let compare = row(&out, group, 3);
    assert_eq!(words(compare, &[0, 4, 8]), [1, 1, 2]);
    assert_eq!(words(compare, &[0x18, 0x1c]), [1 << 16, 2]);

    let out = record(&with_equations(66), group);
    assert_eq!(
        words(&out, &[4, 8, 0x0c, 0x10, 0x14]),
        [70, 0xffff_fffd, u32::MAX, 0x3f, 0]
    );
    assert_eq!(words(row(&out, group, 69), &[0, 4]), [3, 0xffff_0001]);
    assert!(out[0x110 + 70 * 0x90..].iter().all(|&byte| byte == 0));
}

fn refused(image: &Image) -> Option<Refused> {
    with(image, |records| records.err())
}

#[test]
fn gp100_perf_records_refuse_what_they_cannot_send() {
    assert_eq!(refused(&p100()), None);

    let mut image = p100();
    let pstates = address(&image, PSTATES);
    image.rom[pstates + 7] = 14;
    image.rom[pstates + PSTATE_ROW + 2 * (3 + 6 * DOMAIN_COUNT)] = 14;
    install_virtual_pstates(&mut image, [0; 4], &[14]);
    assert_eq!(refused(&image), Some(Refused::NoP0));

    // A gap, and header bytes that name a row without an object.
    for (named, levels, expected) in [
        ([0; 4], &[15, 0xff, 15][..], Refused::VirtualPstate(2)),
        ([0; 4], &[0xff, 15], Refused::VirtualPstate(1)),
        ([1, 0, 0, 0], &[15, 0xff], Refused::Named(6)),
        ([0, 1, 0, 0], &[15, 0xff], Refused::Named(7)),
        ([0, 0, 1, 0], &[15, 0xff], Refused::Named(8)),
        ([0, 0, 0, 1], &[15, 0xff], Refused::Named(11)),
    ] {
        let mut image = p100();
        install_virtual_pstates(&mut image, named, levels);
        assert_eq!(refused(&image), Some(expected), "{named:?} {levels:?}");
    }
    // Bits 12, 13 and 26 to 31 of a word belong to no clock.
    for (byte, bits) in [(1, 0x10), (1, 0x20), (3, 0x04), (3, 0x80)] {
        let mut image = p100();
        let word = address(&image, VIRTUAL) + VIRTUAL_ROW + VIRTUAL_BYTES + 1 + 4 * 3;
        image.rom[word + byte] |= bits;
        assert_eq!(refused(&image), Some(Refused::VirtualPstate(1)));
    }

    // The fuse variable: the flag to use the default value for another version, a default value of more
    // than 16 bits, an offset.
    for (at, value) in [(12, 1), (12, 3), (15, 1), (16, 1), (21, 1), (24, 0x80)] {
        let mut image = p100();
        let fuse = address(&image, VFE) + VARIABLE_ROW;
        image.rom[fuse + at] = value;
        assert_eq!(refused(&image), Some(Refused::FuseVariable(0)), "{at}");
        // In a variable of another type these bytes are not a fuse's.
        image.rom[fuse] = VAR_VOLTAGE;
        assert_eq!(refused(&image), None, "{at}");
    }

    // More equations than the masks have bits, and an unused one before the last.
    assert_eq!(refused(&with_equations(124)), None);
    let too_many = Some(Refused::Group(PerfGroup::VfeVariables));
    assert_eq!(refused(&with_equations(125)), too_many);
    let mut image = with_equations(2);
    let unused = address(&image, VFE) + VARIABLE_ROW + 4 * 0x19 + 4 * 0x18;
    image.rom[unused..unused + 3].copy_from_slice(&[0, 0xff, 0xff]);
    assert_eq!(refused(&image), too_many);
}

#[test]
fn gp100_perf_records_leave_a_short_output_alone() {
    with(&p100(), |records| {
        let records = records.unwrap();
        for group in PerfGroup::ALL {
            let len = group.window().region as usize;
            let mut short = vec![0xa5; len - 1];
            assert_eq!(records.write(group, &mut short), Err(Refused::Buffer));
            assert!(short.iter().all(|&byte| byte == 0xa5));
            // A longer one stays as it is behind the window.
            let mut long = vec![0xa5; len + 4];
            records.write(group, &mut long).unwrap();
            assert_eq!(long[len..], [0xa5; 4]);
        }
    });
}

/// The PERF groups in a recording of what NVIDIA's driver sent to a card's PMU: the replay image of
/// #2277 (`gp100_replay.rs`). A 16-byte header (`GP1RPLY1` or `GP1RPLY2`, number of records, length),
/// then for each record 20 bytes (kind at 1, unit at 2, class at 3, offset at 4, size at 8, number of
/// bytes that follow at 16) and its bytes up to the last one that is not zero.
fn recorded(recording: &[u8], group: PerfGroup) -> Option<Vec<u8>> {
    let window = group.window();
    assert!(recording.starts_with(b"GP1RPLY"), "not a replay image");
    let mut at = 16;
    for _ in 0..idx::u32(recording, 8) {
        let (header, rest) = recording[at..].split_at(20);
        let used = idx::u32(header, 16) as usize;
        if header[1..4] == [1, 0x13, window.class] {
            assert_eq!(
                words(header, &[4, 8]),
                [window.surface, window.region],
                "{group:?}: other window"
            );
            let mut record = rest[..used].to_vec();
            record.resize(window.region as usize, 0);
            return Some(record);
        }
        at += 20 + used;
    }
    None
}

/// The places that differ. Never a value: both sides belong to one card. A slot of the virtual P-states
/// that no header byte names has 0x28 when the group is sent and 0xff in a super-surface that was read
/// later [O], so that is not a difference.
fn difference(group: PerfGroup, ours: &[u8], recorded: &[u8]) -> Option<String> {
    let (header, entry) = layout(group);
    let mut places = Vec::new();
    let mut rows = std::collections::BTreeMap::<usize, Vec<usize>>::new();
    for at in (0..ours.len()).filter(|&at| ours[at] != recorded[at]) {
        let slot = group == PerfGroup::VirtualPstates && (0x28..0x38).contains(&at);
        if slot && (ours[at], recorded[at]) == (0x28, 0xff) {
            continue;
        }
        match at.checked_sub(header) {
            None => places.push(format!("header+{at:#04x}")),
            Some(at) => rows.entry(at % entry).or_default().push(at / entry),
        }
    }
    places.extend(
        rows.iter()
            .map(|(at, rows)| format!("+{at:#04x} in rows {rows:?}")),
    );
    (!places.is_empty()).then(|| places.join("; "))
}

#[test]
fn gp100_perf_records_difference_names_places_only() {
    let group = PerfGroup::VirtualPstates;
    let ours = record(&p100(), group);
    let mut other = ours.clone();
    // Slot 4 is not named, slot 0 is.
    other[0x2c] = 0xff;
    assert_eq!(difference(group, &ours, &other), None);
    (other[0x28], other[0x40 + 0x110 + 6], other[0x40 + 6]) = (0xff, 0x77, 0x77);
    other[0x2c] = 0x77;
    assert_eq!(
        difference(group, &ours, &other).unwrap(),
        "header+0x28; header+0x2c; +0x06 in rows [0, 1]"
    );

    let mut recording = b"GP1RPLY2\x02\0\0\0\0\0\0\0".to_vec();
    for (group, used) in [(PerfGroup::Pstates, 4u32), (group, 8)] {
        let window = group.window();
        recording.extend_from_slice(&[0, 1, 0x13, window.class]);
        for word in [window.surface, window.region, 0, used] {
            recording.extend_from_slice(&word.to_le_bytes());
        }
        recording.resize(recording.len() + used as usize, window.class);
    }
    let found = recorded(&recording, group).unwrap();
    assert_eq!(found.len(), group.window().region as usize);
    assert_eq!(used(&found), (0..8).collect::<Vec<_>>());
    assert_eq!(recorded(&recording, PerfGroup::VfeEquations), None);
}

/// Compares the records of one card with the ones that NVIDIA's driver sent to it. Both files belong
/// to that card and stay private: `GP100_BOARD_ROM` is its raw PROM image, `GP100_STOCK_IMAGE` its
/// replay image. A check that does not hold is named, and the groups are compared all the same.
#[test]
#[ignore = "needs the private VBIOS image and recording of one Tesla P100"]
fn gp100_perf_records_equal_the_recorded_ones() {
    let read = |name: &str| {
        let path = std::env::var_os(name).unwrap_or_else(|| panic!("{name} is not set"));
        std::fs::read(path).unwrap_or_else(|error| panic!("{name}: {error}"))
    };
    let (image, recording) = (read("GP100_BOARD_ROM"), read("GP100_STOCK_IMAGE"));
    let rom = Gp100Rom::new(&image).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = PerfRecords::unchecked(&rom, &tables).unwrap();
    let mut failed = false;
    for (name, result) in [
        ("all checks", records.check()),
        ("virtual P-states", records.check_virtual_pstates()),
        ("fuse variables", records.check_fuse_variables()),
    ] {
        failed |= result.is_err();
        std::println!("{name}: {result:?}");
    }
    for group in PerfGroup::ALL {
        let mut ours = vec![0; group.window().region as usize];
        let result = match (recorded(&recording, group), records.write(group, &mut ours)) {
            (None, _) => Some(String::from("not in the recording")),
            (_, Err(refused)) => Some(format!("refused, {refused:?}")),
            (Some(recorded), Ok(())) => difference(group, &ours, &recorded),
        };
        failed |= result.is_some();
        std::println!("{group:?}: {}", result.as_deref().unwrap_or("equal"));
    }
    assert!(!failed, "not equal to the recording");
}
