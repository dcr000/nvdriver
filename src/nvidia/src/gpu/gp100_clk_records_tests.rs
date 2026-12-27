extern crate std;

use super::super::{
    gp100_clock_tables::tests::{self as clock_fixture, pointer},
    gp100_perf_tables::tests as perf_fixture,
    gp100_vbios_tables::fixture::{self, table, Image},
    gp100_voltage::tests as voltage_fixture,
};
use super::*;
use std::{format, string::String, vec, vec::Vec};

/// Nominal, lowest and highest MHz of each domain in P0. The fixed ones are those of the fixture.
pub const P0: [(u16, u16, u16); DOMAIN_COUNT] = [
    (810, 405, 2657),
    (1544, 1544, 2657),
    (1544, 1544, 2657),
    (203, 203, 203),
    (1670, 1670, 2657),
    (810, 810, 1296),
    (88, 88, 88),
    (28, 28, 28),
    (810, 648, 1080),
    (3, 3, 3),
];

/// Pointers in BIT `C`, and where the rows start.
const CLOCKS: usize = 0x08;
const PROGRAMS: usize = 0x0c;
const FLLS: usize = 0x10;
const VINS: usize = 0x14;
const CONTROLLERS: usize = 0x18;
const CLOCK_ROW: usize = 7;
const PROGRAM_ROW: usize = 8;
const FLL_ROW: usize = 6;
const VIN_ROW: usize = 9;
const CONTROLLER_ROW: usize = 6;

/// Device ID and voltage domain of the VINs: GPC0 to GPC5, the SRAM rail, and one for LTC, XBAR and
/// SYS. The order follows `UNITS`; the IDs of the last two are made up.
const VIN_IDS: [(u8, u8); 8] = [
    (3, 0),
    (4, 0),
    (5, 0),
    (6, 0),
    (7, 0),
    (8, 0),
    (10, 1),
    (0, 0),
];

/// Made-up calibrations, not in the order of the table.
fn calibration() -> Vec<VinCalibration> {
    VIN_IDS
        .iter()
        .rev()
        .map(|&(id, _)| VinCalibration {
            id,
            slope: 0x1000 + u32::from(id),
            intercept: 0x2_0000 + u32::from(id),
        })
        .collect()
}

/// FLLs, VINs and controllers in the shape of a P100's: nine FLLs in the order of NVIDIA's answer
/// (`UNITS`) with two VINs each. One disabled row ends each table.
fn install_flls(image: &mut Image, stride: u8) {
    let mut flls = Vec::new();
    let mut controllers = Vec::new();
    for (index, [ids, params, vins, domain]) in UNITS.into_iter().enumerate() {
        let (index, id) = (index as u8, (ids >> 16) as u8);
        let domain = DOMAINS.meta.iter().position(|d| d.1 == domain).unwrap() as u8;
        let mut fll = vec![1, domain, id, 0x28, 0, vins as u8, (vins >> 8) as u8];
        fll.extend_from_slice(&[(ids >> 24) as u8 | (params as u8) << 5, 0, 3, index]);
        fll.extend_from_slice(&[0x95, 1, 0x2a, 3]); // 405 and 810 MHz
        flls.push(fll);
        // Every field has a value of its own.
        let mut controller = vec![1, domain, id, 1, 0x15, 1];
        controller.extend((6..34).map(|at| if at % 4 == 1 { 0 } else { at + index }));
        controller[32..34].copy_from_slice(&(-7i16).to_le_bytes());
        controller[28..30].copy_from_slice(&(-9i16).to_le_bytes());
        controller.resize(stride.into(), 0);
        controllers.push(controller);
    }
    flls.push(vec![
        0, 0, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0, 0,
    ]);
    controllers.push(vec![0; stride.into()]);
    let mut vins: Vec<_> = VIN_IDS.iter().map(|&(id, rail)| [1, rail, id]).collect();
    vins.push([0, 0, 0xff]);

    let rows: Vec<&[u8]> = flls.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, 15, 10, 0x40, 0x04], &rows));
    image.clock_pointer(FLLS, at);
    let rows: Vec<&[u8]> = vins.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 9, 3, 9, 0x0a, 0, 0, 0, 0], &rows));
    image.clock_pointer(VINS, at);
    let rows: Vec<&[u8]> = controllers.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, stride, 10, 100, 0], &rows));
    image.clock_pointer(CONTROLLERS, at);
}

/// A synthetic P100 image: GPC with one FLL program (4) for two rails, DISP with four programs (0
/// to 3) for two rails, four slaves and four fixed clocks. Its one P-state has the VBIOS level
/// `level`.
fn image(level: u8, p0: &[(u16, u16, u16); DOMAIN_COUNT]) -> Image {
    let mut image = Image::new();
    voltage_fixture::install(&mut image);
    perf_fixture::install(&mut image, 0x10);
    clock_fixture::install(&mut image, 34);
    // The two base clocks name the P-state by its level.
    let base = idx::u32(&image.rom, fixture::PERF + 0x38) as usize + 0x10;
    (image.rom[base], image.rom[base + 41]) = (level, level);
    install(&mut image, level, p0);
    image
}

/// The tables that no other test has: FLLs with their VINs and controllers, and P-states with one
/// row.
pub fn install(image: &mut Image, level: u8, p0: &[(u16, u16, u16); DOMAIN_COUNT]) {
    install_flls(image, 34);
    let mut row = vec![level, 0, 0];
    for (nominal, min, max) in p0 {
        row.extend_from_slice(&nominal.to_le_bytes());
        row.extend_from_slice(&(u32::from(*min) | u32::from(*max) << 14).to_le_bytes());
    }
    let header = [0x50, 10, 3, 1, 6, 10, 0, level, 0, 1];
    let at = image.put(&table(&header, &[&row]));
    image.perf_pointer(0, at);
}

fn p100() -> Image {
    image(15, &P0)
}

fn with<R>(image: &Image, check: impl FnOnce(Result<ClkRecords<'_>, Refused>) -> R) -> R {
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = ClkRecords::new(&rom, &tables);
    check(records)
}

/// The record of `group`. The output starts dirty, so a byte that is not written shows.
fn record(records: &ClkRecords<'_>, group: ClkGroup) -> Vec<u8> {
    let mut out = vec![0xa5; group.set_window().len];
    build(records, group, &calibration(), &mut out).unwrap();
    out
}

fn build(
    records: &ClkRecords<'_>,
    group: ClkGroup,
    calibration: &[VinCalibration],
    out: &mut [u8],
) -> Result<(), Refused> {
    match group {
        ClkGroup::Domain => records.domains(out),
        ClkGroup::Prog => records.programs(out),
        ClkGroup::Adc => records.vins(calibration, out),
        ClkGroup::Nafll => records.flls(out),
        ClkGroup::VfPoint => records.points(out),
        ClkGroup::FreqController => records.controllers(out),
    }
}

/// In the order in which the PMU gets them.
const GROUPS: [ClkGroup; 6] = [
    ClkGroup::Domain,
    ClkGroup::Prog,
    ClkGroup::Adc,
    ClkGroup::Nafll,
    ClkGroup::VfPoint,
    ClkGroup::FreqController,
];

fn word(bytes: &[u8], at: usize) -> u32 {
    idx::u32(bytes, at)
}

fn row(record: &[u8], group: ClkGroup, index: usize) -> &[u8] {
    let window = group.set_window();
    &record[window.header + index * window.entry..][..window.entry]
}

/// The bytes of a row that are not zero, by offset.
fn nonzero(row: &[u8]) -> Vec<(usize, u8)> {
    row.iter()
        .copied()
        .enumerate()
        .filter(|(_, byte)| *byte != 0)
        .collect()
}

#[test]
fn gp100_clk_records_domains() {
    let record = with(&p100(), |r| record(&r.unwrap(), ClkGroup::Domain));
    // Ten objects, the six programmable ones, 1000 ms, two rails, auxiliary clocks GPC and MCLK.
    assert_eq!(record[..12], [1, 0xff, 1, 0, 10, 0, 0, 0, 0xff, 3, 0, 0]);
    assert_eq!(word(&record, 0x0c), 0x137);
    assert_eq!(word(&record, 0x14), 1000);
    assert_eq!(record[0x24], 2);
    assert_eq!(record[0x50..0x53], [0, 3, 0xff]);
    assert!(record[0x53..0x60].iter().all(|byte| *byte == 0xff));

    let row = |index| nonzero(row(&record, ClkGroup::Domain, index));
    // GPC2CLK: master of XBAR, LTC and SYS with program 4.
    assert_eq!(
        row(0),
        [
            (0, 5),
            (4, 0x0d),
            (9, 0x10),
            (0x0c, 1),
            (0x0d, 1),
            (0x18, 3),
            (0x1c, 4),
            (0x1d, 4),
            (0x55, 1),
            (0x5c, 0x16),
        ]
    );
    // LTC2CLK: a slave of domain 0.
    assert_eq!(
        row(2),
        [
            (0, 6),
            (4, 0x15),
            (9, 0x20),
            (0x0c, 1),
            (0x0d, 1),
            (0x18, 3),
            (0x1c, 7),
            (0x1d, 7),
            (0x55, 1),
        ]
    );
    // MCLK is a fixed clock: ID, domain and frequency, nothing that could change it.
    assert_eq!(row(3), [(0, 3), (4, 5), (8, 0x10), (0x14, 203)]);
    // HUB2CLK: a slave of domain 8 in the group without noise-aware clocks.
    assert_eq!(
        row(5),
        [
            (0, 6),
            (4, 0x10),
            (0x0a, 1),
            (0x0d, 2),
            (0x18, 3),
            (0x1c, 5),
            (0x1d, 5),
            (0x55, 0xff),
            (0x59, 8),
        ]
    );
    // DISPCLK: master of HUB with programs 0 to 3.
    assert_eq!(
        row(8),
        [
            (0, 5),
            (4, 7),
            (8, 0x40),
            (0x0d, 2),
            (0x18, 3),
            (0x1d, 3),
            (0x55, 0xff),
            (0x5c, 0x20),
        ]
    );
    // Every domain bit once: NVIDIA's mask of the ten domains.
    let window = ClkGroup::Domain.set_window();
    let domains = (0..32).fold(0, |mask, i| {
        mask | word(&record, window.header + i * window.entry + 8)
    });
    assert_eq!(domains, 0x39_f050);
    assert!(record[window.header + 10 * window.entry..]
        .iter()
        .all(|byte| *byte == 0));
}

#[test]
fn gp100_clk_records_programs() {
    let record = with(&p100(), |r| record(&r.unwrap(), ClkGroup::Prog));
    assert_eq!(record[..12], [2, 0xff, 2, 0, 11, 0, 0, 0, 0xff, 7, 0, 0]);
    // Four slaves and two VF entries in a row.
    assert_eq!(record[0x28..0x2a], [4, 2]);
    let row = |index| row(&record, ClkGroup::Prog, index);

    // The GPC program: FLL, ratios, equation 0 for both rails, points 0 to 79 and 80 to 159.
    let gpc = row(4);
    assert_eq!(
        (gpc[0], gpc[6], idx::u16(gpc, 8), gpc[0x0d]),
        (3, 2, 1800, 1)
    );
    assert_eq!(gpc[0x0e..0x1a], [0, 0, 0, 0, 79, 0, 0, 0, 80, 0, 159, 0]);
    assert_eq!(gpc[0x5d..0x65], [1, 0x40, 2, 0x30, 4, 0x20, 0xff, 0]);
    // Byte 5 of its VBIOS row, and nothing else before the slaves.
    let words = nonzero(&gpc[0x1a..0x5d]);
    assert_eq!(words, [(0x50 - 0x1a, 0x40)]);

    // The first DISP program: a clock for HUB, equations 2 and 3, a point on each rail.
    let disp = row(0);
    assert_eq!((disp[0], disp[6], idx::u16(disp, 8)), (4, 1, 405));
    assert_eq!(
        disp[0x0e..0x1a],
        [2, 0, 160, 0, 160, 0, 3, 0, 161, 0, 161, 0]
    );
    assert_eq!((disp[0x5e], idx::u16(disp, 0x60)), (5, 810));
    assert_eq!(row(3)[0x10..0x1a], [166, 0, 166, 0, 3, 0, 167, 0, 167, 0]);

    // A slave program has its source and maximum only. An unused one has no curve.
    assert_eq!(nonzero(row(6)), [(0, 1), (6, 2), (8, 0xa4), (9, 6)]);
    assert_eq!(
        row(9)[0x0e..0x1a],
        [0xff, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0, 0xff, 0xff, 0xff, 0xff]
    );
}

/// The image with `words` in bytes 5 to 12 of the VBIOS row of `program`.
fn with_words(mut image: Image, program: usize, words: [u32; 2]) -> Image {
    let at = pointer(&image, PROGRAMS) + PROGRAM_ROW + program * 29 + 5;
    for (n, word) in words.into_iter().enumerate() {
        image.rom[at + 4 * n..][..4].copy_from_slice(&word.to_le_bytes());
    }
    image
}

/// Only the FLL program of a master has these words, and the step calculated from the second one.
#[test]
fn gp100_clk_records_smoothing_of_an_fll_program() {
    let plain = with(&p100(), |r| record(&r.unwrap(), ClkGroup::Prog));
    // 10000 uV * 30 / 4096 is 73.2. The program of XBAR is a slave on an FLL.
    let image = with_words(p100(), 4, [0x0403_0201, 30]);
    let image = with_words(image, 6, [0x1413_1211, u32::MAX]);
    let changed = with(&image, |r| record(&r.unwrap(), ClkGroup::Prog));
    for index in 0..11 {
        let mut expected = row(&plain, ClkGroup::Prog, index).to_vec();
        if index == 4 {
            expected[0x50..0x5c].copy_from_slice(&[1, 2, 3, 4, 30, 0, 0, 0, 73, 0, 0, 0]);
        }
        assert_eq!(row(&changed, ClkGroup::Prog, index), expected, "{index}");
    }

    let step = |ramp_rate| {
        with(&with_words(p100(), 4, [0, ramp_rate]), |r| {
            r.map(|r| word(row(&record(&r, ClkGroup::Prog), ClkGroup::Prog, 4), 0x58))
        })
    };
    // 70.8 and 75.7 are rounded down as well.
    assert_eq!([0, 29, 31].map(step), [Ok(0), Ok(70), Ok(75)]);
    // The highest step of 16 bits, one above, and two that 32 bits would cut off.
    assert_eq!(step(26_843), Ok(65_534));
    for ramp_rate in [26_844, 429_497, u32::MAX] {
        assert_eq!(step(ramp_rate), Err(Refused::Program(4)), "{ramp_rate}");
    }
}

#[test]
fn gp100_clk_records_points() {
    let record = with(&p100(), |r| record(&r.unwrap(), ClkGroup::VfPoint));
    assert_eq!(record[..8], [5, 0xff, 5, 0, 168, 0, 0, 0]);
    let mask: u32 = record[8..0x28].iter().map(|byte| byte.count_ones()).sum();
    assert_eq!((mask, record[8 + 168 / 8]), (168, 0));
    let row = |index| nonzero(row(&record, ClkGroup::VfPoint, index));

    // Core rail, then SRAM rail: 450 to 1240 mV in steps of 10 mV.
    let uv = |uv: u32| uv.to_le_bytes();
    for (index, volts) in [
        (0, uv(450_000)),
        (79, uv(1_240_000)),
        (80, uv(450_000)),
        (81, uv(460_000)),
        (159, uv(1_240_000)),
    ] {
        let mut point = vec![(0, 3)];
        point.extend((8..).zip(volts).filter(|(_, byte)| *byte != 0));
        assert_eq!(row(index), point, "{index}");
    }
    // The DISP programs: their clock, once for each rail.
    let [low, high] = 1080u16.to_le_bytes();
    assert_eq!(row(166), [(0, 2), (6, low), (7, high)]);
    assert_eq!(row(167), row(166));
    assert!(row(168).is_empty());
}

/// Every curve of the programs names its own points, and together they name each point once.
#[test]
fn gp100_clk_records_programs_and_points_agree() {
    with(&p100(), |records| {
        let records = records.unwrap();
        let (programs, points) = (
            record(&records, ClkGroup::Prog),
            record(&records, ClkGroup::VfPoint),
        );
        let mut seen = [0u8; 168];
        for index in 0..11 {
            let program = row(&programs, ClkGroup::Prog, index);
            for rail in (0..2).filter(|_| program[0] != 1) {
                let (first, last) = (
                    idx::u16(program, 0x10 + 6 * rail),
                    idx::u16(program, 0x12 + 6 * rail),
                );
                if first == u16::MAX {
                    continue;
                }
                for at in first..=last {
                    let point = row(&points, ClkGroup::VfPoint, usize::from(at));
                    assert_eq!(point[0] == 3, program[6] == SOURCE_FLL);
                    seen[usize::from(at)] += 1;
                }
            }
        }
        assert_eq!(seen, [1; 168]);
    });
}

/// A rail without an equation would have no curve, and nothing would ask for its voltage.
#[test]
fn gp100_clk_records_refuse_a_rail_without_equation() {
    for (program, rail) in [(0, 0), (0, 1), (4, 0), (4, 1)] {
        let mut image = p100();
        let at = pointer(&image, PROGRAMS) + PROGRAM_ROW + program * 29 + 25 + 2 * rail;
        image.rom[at] = 0xff;
        let refused = Some(Refused::Program(program as u8));
        assert_eq!(with(&image, |r| r.err()), refused, "{program}, {rail}");
    }
}

#[test]
fn gp100_clk_records_refuse_what_is_not_a_p100() {
    let refused = |table: usize, offset: usize, bytes: &[u8]| {
        let mut image = p100();
        let at = pointer(&image, table) + offset;
        image.rom[at..at + bytes.len()].copy_from_slice(bytes);
        with(&image, |r| r.err())
    };
    let mhz = |mhz: u16| mhz.to_le_bytes();
    assert_eq!(refused(CLOCKS, 0, &[0x10]), None);
    // XBAR as a slave of DISP; the GPC program names it as its own, so that goes too.
    let mut image = p100();
    let at = pointer(&image, CLOCKS) + CLOCK_ROW + 9 + 3;
    image.rom[at] = 8;
    let at = pointer(&image, PROGRAMS) + PROGRAM_ROW + 4 * 29 + 13;
    image.rom[at..at + 3].copy_from_slice(&[0xff, 0, 0]);
    assert_eq!(with(&image, |r| r.err()), Some(Refused::Domain(1)));
    // A memory clock that P0 does not have.
    let mclk = CLOCK_ROW + 3 * 9 + 3;
    assert_eq!(refused(CLOCKS, mclk, &[204]), Some(Refused::Domain(3)));
    // LTC with the program of XBAR.
    let ltc = CLOCK_ROW + 2 * 9 + 1;
    assert_eq!(refused(CLOCKS, ltc, &[6, 7]), Some(Refused::Program(6)));
    // DISP one MHz above its P0 maximum, and HUB in the table of a DISP program.
    let disp = PROGRAM_ROW + 3 * 29;
    assert_eq!(
        refused(PROGRAMS, disp + 1, &mhz(1081)),
        Some(Refused::Program(3))
    );
    assert_eq!(
        refused(PROGRAMS, disp + 14, &mhz(1297)),
        Some(Refused::Program(3))
    );
    // HUB's own program.
    assert_eq!(
        refused(PROGRAMS, PROGRAM_ROW + 5 * 29 + 1, &mhz(1297)),
        Some(Refused::Program(5))
    );
    // A slave faster than GPC. 100 % is still accepted.
    let ratio = PROGRAM_ROW + 4 * 29 + 14;
    assert_eq!(refused(PROGRAMS, ratio, &[100]), None);
    assert_eq!(refused(PROGRAMS, ratio, &[101]), Some(Refused::Program(4)));
}

/// A ratio is of the program's clock. Without an FLL the slave's clock is known, and P0 limits it.
#[test]
fn gp100_clk_records_refuse_a_ratio_that_goes_above_p0() {
    // DISP may go higher than HUB, and its last program has HUB as a ratio.
    let mut p0 = P0;
    p0[8].2 = 1300;
    let refused = |percent: u8| {
        let mut image = image(15, &p0);
        let at = pointer(&image, PROGRAMS) + PROGRAM_ROW + 3 * 29;
        image.rom[at] = 0;
        image.rom[at + 1..at + 3].copy_from_slice(&1300u16.to_le_bytes());
        image.rom[at + 14..at + 16].copy_from_slice(&[percent, 0]);
        with(&image, |r| r.err())
    };
    // 1287 and 1300 MHz. HUB's maximum is 1296.
    assert_eq!(refused(99), None);
    assert_eq!(refused(100), Some(Refused::Program(3)));
}

#[test]
fn gp100_clk_records_refuse_a_p0_that_does_not_fit() {
    let refused = |level, change: &dyn Fn(&mut [(u16, u16, u16); DOMAIN_COUNT])| {
        let mut p0 = P0;
        change(&mut p0);
        with(&image(level, &p0), |r| r.err())
    };
    assert_eq!(refused(15, &|_| ()), None);
    // The only P-state is P8.
    assert_eq!(refused(7, &|_| ()), Some(Refused::NoP0));
    // A memory clock that P0 lets go higher or lower.
    assert_eq!(refused(15, &|p| p[3].2 = 204), Some(Refused::Domain(3)));
    assert_eq!(refused(15, &|p| p[3].1 = 202), Some(Refused::Domain(3)));
    assert_eq!(refused(15, &|p| p[8].2 = 1079), Some(Refused::Program(3)));
}

#[test]
fn gp100_clk_records_refuse_more_points_than_a_group_holds() {
    // DISP's first two programs on an FLL: 160 points more.
    let mut image = p100();
    for program in 0..2 {
        let at = pointer(&image, PROGRAMS) + PROGRAM_ROW + program * 29;
        image.rom[at] = 0x21;
    }
    let points = 160 + 2 * 160 + 4;
    assert_eq!(with(&image, |r| r.err()), Some(Refused::Points(points)));
}

#[test]
fn gp100_clk_records_flls() {
    let record = with(&p100(), |r| record(&r.unwrap(), ClkGroup::Nafll));
    // Nine objects, and each FLL sets its own lookup table.
    assert_eq!(record[..12], [1, 1, 4, 0, 9, 0, 0, 0, 0xff, 1, 0, 0]);
    assert_eq!(word(&record, 0x0c), 0x1ff);
    // The lookup table and the two masks as in NVIDIA's answer about these FLLs.
    assert_eq!(
        (word(&record, 0x10), word(&record, 0x14)),
        (10_000, 450_000)
    );
    assert_eq!(record[0x18..0x1c], [80, 0, 0x40, 0x04]);
    assert_eq!(word(&record, 0x1c), UNITS_HEADER[5].1);
    assert_eq!(word(&record, 0x20), UNITS_HEADER[6].1);

    let fll = |index| nonzero(row(&record, ClkGroup::Nafll, index));
    // GPC1: ID 4, MDIV 16, VINs 1 and 6, rail 1, 405 MHz, GPC2CLK, hysteresis 10, cutoff 810 MHz,
    // equation 3, controller 1, and its own bit.
    let gpc1 = [
        (0, 1),
        (4, 4),
        (5, 16),
        (6, 1),
        (7, 6),
        (8, 1),
        (0x0a, 0x95),
        (0x0b, 1),
        (0x0c, 1),
        (0x11, 0x10),
        (0x16, 10),
        (0x1c, 1),
        (0x1e, 0x2a),
        (0x1f, 3),
        (0x20, 3),
        (0x22, 1),
        (0x24, 1),
        (0x28, 2),
    ];
    assert_eq!(fll(1), gpc1);
    // LTC: ID 1, VINs 7 and 6, rail 0, and the flag that the GPC FLLs do not have.
    let ltc = row(&record, ClkGroup::Nafll, 6);
    assert_eq!(ltc[4..9], [1, 16, 7, 6, 0]);
    assert_eq!(
        (word(ltc, 0x10), ltc[0x23], word(ltc, 0x28)),
        (0x2000, 1, 1 << 6)
    );
    assert!(fll(9).is_empty());
}

#[test]
fn gp100_clk_records_vins() {
    let record = with(&p100(), |r| record(&r.unwrap(), ClkGroup::Adc));
    assert_eq!(record[..12], [1, 3, 3, 0, 8, 0, 0, 0, 0xff, 0, 0, 0]);
    // Version 1.0, and the bit that lets the firmware switch a VIN off.
    assert_eq!(
        (record[0x0c..0x10].to_vec(), word(&record, 0x10)),
        (vec![1, 1, 0, 0], 0xff)
    );
    // The mask has the IDs of the FLLs, not their indices: GPC0 is 3. All nine use the SRAM VIN.
    for (index, id, flls) in [
        (0, 3, 1 << 3),
        (5, 8, 1 << 8),
        (6, 10, 0x1ff),
        (7, 0, 0b111),
    ] {
        let vin = row(&record, ClkGroup::Adc, index);
        assert_eq!(vin[..8], [1, 0, 0, 0, id, VIN_IDS[index].1, 0, 1]);
        assert_eq!(
            (word(vin, 8), word(vin, 0x0c), word(vin, 0x10)),
            (flls, 0, 0)
        );
        // The calibration of its own ID.
        assert_eq!(word(vin, 0x18), 0x1000 + u32::from(id));
        assert_eq!(word(vin, 0x1c), 0x2_0000 + u32::from(id));
        assert!(vin[0x20..].iter().all(|byte| *byte == 0));
    }
    assert!(nonzero(row(&record, ClkGroup::Adc, 8)).is_empty());
}

#[test]
fn gp100_clk_records_vins_need_one_calibration_each() {
    with(&p100(), |records| {
        let records = records.unwrap();
        let mut out = vec![0xa5; ClkGroup::Adc.set_window().len];
        let mut refused = |change: &dyn Fn(&mut Vec<VinCalibration>)| {
            let mut calibration = calibration();
            change(&mut calibration);
            let result = records.vins(&calibration, &mut out);
            assert_eq!(result.is_err(), out.iter().all(|byte| *byte == 0xa5));
            result.err()
        };
        // calibration()[1] is the SRAM VIN (index 6), [2] is GPC5 (index 5).
        assert_eq!(refused(&|c| c[1].slope = 0), Some(Refused::Vin(6)));
        assert_eq!(refused(&|c| c[1].id = 9), Some(Refused::Vin(6)));
        assert_eq!(refused(&|c| c[1].id = 8), Some(Refused::Vin(5)));
        assert_eq!(refused(&|c| c.truncate(7)), Some(Refused::Calibrations(7)));
        assert_eq!(refused(&|c| c.push(c[0])), Some(Refused::Calibrations(9)));
        assert_eq!(refused(&|c| c.clear()), Some(Refused::Calibrations(0)));
        assert_eq!(refused(&|_| ()), None);
    });
}

#[test]
fn gp100_clk_records_controllers() {
    let short = with(&p100(), |r| record(&r.unwrap(), ClkGroup::FreqController));
    assert_eq!(short[..12], [1, 0xff, 6, 0, 9, 0, 0, 0, 0xff, 1, 0, 0]);
    assert_eq!((word(&short, 0x0c), word(&short, 0x10)), (100, 0));
    let sys = row(&short, ClkGroup::FreqController, 8);
    let vbios = {
        let image = p100();
        let at = pointer(&image, CONTROLLERS) + CONTROLLER_ROW + 8 * 34;
        image.rom[at..at + 34].to_vec()
    };
    // ID 0, mode 1, SYS2CLK.
    assert_eq!(sys[..0x0c], [1, 0, 0, 0, 0, 0, 1, 0, 0, 0x80, 0, 0]);
    assert_eq!(sys[0x0c..0x14], vbios[26..34]);
    assert_eq!(sys[0x24..0x38], vbios[6..26]);
    assert_eq!(sys[0x38..0x3a], [0x15, 1]);
    assert!(sys[0x14..0x24].iter().all(|byte| *byte == 0));
    // The two bytes that such a short row does not have.
    assert_eq!(nonzero(&sys[0x3a..]), [(0, 0xff), (4, 0xff)]);

    // Rows of 42 bytes: the same record, but the two extra bytes are the VBIOS's, if they are
    // equal.
    let mut image = p100();
    install_flls(&mut image, 42);
    let mut long = with(&image, |r| record(&r.unwrap(), ClkGroup::FreqController));
    let window = ClkGroup::FreqController.set_window();
    for index in 0..9 {
        for at in [0x3a, 0x3e].map(|at| window.header + index * window.entry + at) {
            assert_eq!(long[at], 0);
            long[at] = 0xff;
        }
    }
    assert_eq!(long, short);
    let extra = pointer(&image, CONTROLLERS) + CONTROLLER_ROW + 2 * 42 + 34;
    let build = |extra: &[(usize, u8)], image: &Image, at: usize| {
        let mut rom = image.rom.clone();
        for (offset, value) in extra {
            rom[at + offset] = *value;
        }
        let rom = Gp100Rom::new(&rom).unwrap();
        let tables = Gp100Tables::from_rom(&rom).unwrap();
        let records = ClkRecords::new(&rom, &tables)?;
        let mut out = vec![0; ClkGroup::FreqController.set_window().len];
        records.controllers(&mut out).map(|()| {
            let row = row(&out, ClkGroup::FreqController, 2);
            nonzero(&row[0x3a..])
        })
    };
    assert_eq!(
        build(&[(0, 1), (4, 1)], &image, extra).unwrap(),
        [(0, 1), (4, 1)]
    );
    for unknown in [
        [(0, 1)],
        [(4, 1)],
        [(1, 1)],
        [(2, 1)],
        [(5, 1)],
        [(6, 1)],
        [(3, 1)],
        [(7, 1)],
    ] {
        assert_eq!(build(&unknown, &image, extra), Err(Refused::Controller(2)));
    }
}

#[test]
fn gp100_clk_records_refuse_other_flls() {
    let refused = |changes: &[(usize, usize, &[u8])]| {
        let mut image = p100();
        for (table, offset, bytes) in changes {
            let at = pointer(&image, *table) + offset;
            image.rom[at..at + bytes.len()].copy_from_slice(bytes);
        }
        with(&image, |r| r.err())
    };
    assert_eq!(refused(&[]), None);
    let fll = |index: usize| FLL_ROW + index * 15;
    let controller = |index: usize| CONTROLLER_ROW + index * 34;
    // nvgpu's ID 9 is all GPCs together. It is on GPC2CLK here, but no P100 has it.
    let id = [
        (FLLS, fll(1) + 2, &[9u8][..]),
        (CONTROLLERS, controller(1) + 2, &[9][..]),
    ];
    assert_eq!(refused(&id), Some(Refused::Fll(1)));
    // The FLLs of LTC and XBAR on each other's domain.
    let swapped = [
        (FLLS, fll(6) + 1, &[1u8][..]),
        (FLLS, fll(7) + 1, &[2][..]),
        (CONTROLLERS, controller(6) + 1, &[1][..]),
        (CONTROLLERS, controller(7) + 1, &[2][..]),
    ];
    assert_eq!(refused(&swapped), Some(Refused::Fll(6)));
    // Voltage selection 2, and no cutoff clock.
    assert_eq!(
        refused(&[(FLLS, fll(2) + 3, &[0x2a])]),
        Some(Refused::Fll(2))
    );
    assert_eq!(
        refused(&[(FLLS, fll(2) + 13, &[0, 0])]),
        Some(Refused::Fll(2))
    );
    // No FLL for SYS, and a gap before it.
    let blank = [0, 0, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0, 0];
    assert_eq!(refused(&[(FLLS, fll(8), &blank)]), Some(Refused::Domain(4)));
    assert_eq!(refused(&[(FLLS, fll(3), &blank)]), Some(Refused::Fll(4)));
    // GPC5 takes the VIN of GPC4, and its own is blank.
    let gap = [
        (FLLS, fll(5) + 5, &[4u8][..]),
        (VINS, VIN_ROW + 5 * 3, &[0, 0, 0xff][..]),
    ];
    assert_eq!(refused(&gap), Some(Refused::Vin(6)));
    // The limits of a controller in the wrong order: voltage, frequency, and the two hystereses.
    let limits: [(usize, &[u8]); 4] = [
        (18, &[0, 0, 0, 0x7f]),
        (28, &[0xff, 0x7f]),
        (30, &[0, 0x80]),
        (32, &[1, 0]),
    ];
    for (offset, bytes) in limits {
        let change = [(CONTROLLERS, controller(3) + offset, bytes)];
        assert_eq!(refused(&change), Some(Refused::Controller(3)), "{offset}");
    }
    // Controllers that never run.
    let period = [(CONTROLLERS, 4, &[0u8, 0][..])];
    let header = Error::Header(vbios::Table::FreqControllers);
    assert_eq!(refused(&period), Some(Refused::Table(header)));
}

#[test]
fn gp100_clk_records_refuse_a_missing_fll_and_a_controller_gap() {
    let blank = [0, 0, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0xff, 0xff, 0, 0, 0, 0];
    // Without the FLL of GPC5. The later rows move up, so there is no gap.
    let mut image = p100();
    let at = pointer(&image, FLLS) + FLL_ROW + 5 * 15;
    image.rom.copy_within(at + 15..at + 4 * 15, at);
    image.rom[at + 3 * 15..at + 4 * 15].copy_from_slice(&blank);
    assert_eq!(with(&image, |r| r.err()), Some(Refused::Flls(8)));
    // The controllers from GPC5 on move down, and their FLLs name the new rows.
    let mut image = p100();
    let at = pointer(&image, CONTROLLERS) + CONTROLLER_ROW + 5 * 34;
    image.rom.copy_within(at..at + 4 * 34, at + 34);
    image.rom[at..at + 34].fill(0);
    for fll in 5..9 {
        let at = pointer(&image, FLLS) + FLL_ROW + fll * 15;
        image.rom[at + 10] += 1;
    }
    assert_eq!(with(&image, |r| r.err()), Some(Refused::Controller(6)));
}

#[test]
fn gp100_clk_records_leave_the_output_alone_on_an_error() {
    with(&p100(), |records| {
        let records = records.unwrap();
        for group in GROUPS {
            let mut short = vec![0xa5; group.set_window().len - 1];
            assert_eq!(
                build(&records, group, &calibration(), &mut short),
                Err(Refused::Buffer)
            );
            assert!(short.iter().all(|byte| *byte == 0xa5));
            // Nothing behind the window is touched.
            let mut long = vec![0xa5; group.set_window().len + 4];
            build(&records, group, &calibration(), &mut long).unwrap();
            assert_eq!(long[group.set_window().len..], [0xa5; 4]);
        }
    });
}

/// Offset and bytes of a request (kind, unit, class or function) in a recording of what NVIDIA's
/// driver sent to a card's PMU: the replay image of #2277 (`gp100_replay.rs`). A 16-byte header
/// (`GP1RPLY1` or `GP1RPLY2`, number of records, length), then for each record 20 bytes (kind at 1,
/// unit at 2, class or function at 3, offset at 4, size at 8, number of bytes that follow at 16)
/// and its bytes up to the last one that is not zero.
pub fn recorded_request(recording: &[u8], request: [u8; 3]) -> Option<(usize, Vec<u8>)> {
    assert!(recording.starts_with(b"GP1RPLY"), "not a replay image");
    let mut at = 16;
    for _ in 0..word(recording, 8) {
        let (header, rest) = recording[at..].split_at(20);
        let used = word(header, 16) as usize;
        if header[1..4] == request {
            let mut record = rest[..used].to_vec();
            record.resize(word(header, 8) as usize, 0);
            return Some((word(header, 4) as usize, record));
        }
        at += 20 + used;
    }
    None
}

fn recorded(recording: &[u8], group: ClkGroup) -> Option<Vec<u8>> {
    let window = group.set_window();
    let request = [1, super::super::pmu_clk_groups::UNIT_CLK, group as u8];
    let (offset, record) = recorded_request(recording, request)?;
    let place = (offset, record.len());
    assert_eq!(
        place,
        (window.offset, window.len),
        "{group:?}: other window"
    );
    Some(record)
}

/// Whether byte `at` of a program's row of type `kind` is padding. NVIDIA's driver does not clear
/// it [O].
/// - 0x0f and 0x15, the second byte of a VF entry: padding according to #332 (GP107). The unused
///   programs have the same bytes there as the used ones [O].
/// - 0x5f to 0x6b, between the byte for a slave's domain and the 16 bits for its clock (nvgpu
///   `ctrl_clk_clk_prog_1x_master_table_slave_entry`). They are not the same on two P100s [O].
fn is_padding(group: ClkGroup, kind: u8, at: usize) -> bool {
    group == ClkGroup::Prog
        && match at {
            0x0f | 0x15 => matches!(kind, 3 | 4),
            0x5f | 0x63 | 0x67 | 0x6b => kind == 4,
            _ => false,
        }
}

/// The places that differ, without padding. Never a value: both sides belong to one card.
fn difference(group: ClkGroup, ours: &[u8], recorded: &[u8]) -> Option<String> {
    let window = group.set_window();
    let mut places = Vec::new();
    let mut rows = std::collections::BTreeMap::<usize, Vec<usize>>::new();
    for at in (0..window.len).filter(|&at| ours[at] != recorded[at]) {
        let Some(at) = at.checked_sub(window.header) else {
            places.push(format!("header+{at:#04x}"));
            continue;
        };
        let (index, at) = (at / window.entry, at % window.entry);
        if !is_padding(group, row(ours, group, index)[0], at) {
            rows.entry(at).or_default().push(index);
        }
    }
    places.extend(
        rows.iter()
            .map(|(at, rows)| format!("+{at:#04x} in rows {rows:?}")),
    );
    (!places.is_empty()).then(|| places.join("; "))
}

#[test]
fn gp100_clk_records_difference_names_places_only() {
    let len = ClkGroup::Prog.set_window().len;
    let (ours, mut other) = (vec![0; len], vec![0; len]);
    assert_eq!(difference(ClkGroup::Prog, &ours, &other), None);
    (other[0x29], other[0x30 + 0xb0 + 0x0e]) = (0x77, 0x77);
    assert_eq!(
        difference(ClkGroup::Prog, &ours, &other).unwrap(),
        "header+0x29; +0x0e in rows [1]"
    );
    // Padding is left out, but only in a row that has it there.
    let mut ours = vec![0; len];
    for (index, kind) in [4, 3, 1].into_iter().enumerate() {
        let entry = 0x30 + index * 0xb0;
        ours[entry] = kind;
        other[entry] = kind;
        for (at, value) in [(0x0e, 0), (0x0f, 0x77), (0x5f, 0x77)] {
            other[entry + at] = value;
        }
    }
    other[0x29] = 0;
    assert_eq!(
        difference(ClkGroup::Prog, &ours, &other).unwrap(),
        "+0x0f in rows [2]; +0x5f in rows [1, 2]"
    );

    let mut recording = b"GP1RPLY2\x02\0\0\0\0\0\0\0".to_vec();
    for (class, used) in [(1u8, 4u32), (2, 8)] {
        let group = if class == 1 {
            ClkGroup::Domain
        } else {
            ClkGroup::Prog
        };
        recording.extend_from_slice(&[0, 1, 0x0d, class]);
        for word in [
            group.set_window().offset as u32,
            group.set_window().len as u32,
            0,
            used,
        ] {
            recording.extend_from_slice(&word.to_le_bytes());
        }
        recording.resize(recording.len() + used as usize, class);
    }
    let programs = recorded(&recording, ClkGroup::Prog).unwrap();
    assert_eq!(
        (programs.len(), &programs[..9]),
        (len, &[2, 2, 2, 2, 2, 2, 2, 2, 0][..])
    );
    assert_eq!(recorded(&recording, ClkGroup::VfPoint), None);
}

/// Compares the records of one card with the ones that NVIDIA's driver sent to it. Both files
/// belong to that card and stay private: `GP100_BOARD_ROM` is its raw PROM image,
/// `GP100_STOCK_IMAGE` its replay image. The VINs' calibration is taken from the recording, so
/// those places are always equal. The padding of the programs is not compared: see `is_padding`.
#[test]
#[ignore = "needs the private VBIOS image and recording of one Tesla P100"]
fn gp100_clk_records_equal_the_recorded_ones() {
    let read = |name: &str| {
        let path = std::env::var_os(name).unwrap_or_else(|| panic!("{name} is not set"));
        std::fs::read(path).unwrap_or_else(|error| panic!("{name}: {error}"))
    };
    let (image, recording) = (read("GP100_BOARD_ROM"), read("GP100_STOCK_IMAGE"));
    let rom = Gp100Rom::new(&image).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let records = ClkRecords::new(&rom, &tables).unwrap();
    let mut failed = false;
    for group in GROUPS {
        let Some(recorded) = recorded(&recording, group) else {
            std::println!("{group:?}: not in the recording");
            failed = true;
            continue;
        };
        let calibration: Vec<_> = (0..usize::from(tables.clocks.vins.count()))
            .map(|index| row(&recorded, group, index))
            .map(|vin| VinCalibration {
                id: vin[4],
                slope: word(vin, 0x18),
                intercept: word(vin, 0x1c),
            })
            .collect();
        let mut ours = vec![0; recorded.len()];
        let result = match build(&records, group, &calibration, &mut ours) {
            Ok(()) => difference(group, &ours, &recorded),
            Err(refused) => Some(format!("refused, {refused:?}")),
        };
        failed |= result.is_some();
        std::println!("{group:?}: {}", result.as_deref().unwrap_or("equal"));
    }
    assert!(!failed, "not equal to the recording");
}
