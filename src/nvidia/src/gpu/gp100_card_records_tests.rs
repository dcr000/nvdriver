extern crate std;

use super::super::{
    gp100_board_records::tests as board_fixture,
    gp100_clk_records::tests as clk_fixture,
    gp100_perf_records::tests as perf_fixture,
    gp100_secure_boot::start_list::{try_records, StartList, BUFFER_BYTES},
    gp100_vbios_tables::{
        fixture::{self, Image},
        Table,
    },
    gp100_volt_records::tests as volt_fixture,
};
use super::*;
use crate::{gpu::rom_validate, le::idx};
use nv_rs_abi::NvStatus;
use std::{vec, vec::Vec};

/// BIT `P`'s pointer to the VFE tables, and the output type of an equation behind the four variables.
const VFE: usize = 0x20;
const fn output(equation: usize) -> usize {
    7 + 4 * 0x19 + equation * 0x18 + 0x17
}

/// One image with the tables of the tests of all writers.
fn p100() -> Image {
    let mut image = volt_fixture::board();
    perf_fixture::install_virtual_pstates(&mut image, [2, 1, 0, 0xff], &[15, 15, 15, 0xff]);
    clk_fixture::install(&mut image, 15, &clk_fixture::P0);
    // The voltage tests leave equation 4 out, but the PERF records take no table with a gap.
    let equations = idx::u32(&image.rom, fixture::PERF + VFE) as usize + output(0) - 0x17;
    let first = equations..equations + 0x18;
    image.rom.copy_within(first, equations + 4 * 0x18);
    image
}

fn with<R>(
    image: &Image,
    card: &mut board_fixture::Card,
    check: impl FnOnce(Result<CardRecords<'_>, Refused>) -> R,
) -> R {
    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let fuses = VinFuses::read(card).unwrap();
    let mut board = BoardParts::EMPTY;
    check(CardRecords::new(&rom, &tables, &fuses, &mut board))
}

fn p100_records<R>(check: impl FnOnce(CardRecords<'_>) -> R) -> R {
    with(&p100(), &mut board_fixture::card(), |records| {
        check(records.ok().unwrap())
    })
}

/// The window is all zeros before, as the list gives it.
fn written(records: &CardRecords<'_>, group: Group) -> Result<Vec<u8>, Error> {
    let mut window = vec![0; group.bytes as usize];
    records.write(group, &mut window).map(|()| window)
}

#[test]
fn gp100_card_records_has_every_group_of_the_list() {
    p100_records(|records| {
        let (mut buffer, mut answers) = (vec![0; BUFFER_BYTES], None);
        let mut list = StartList {
            records: &records,
            buffer: (&mut buffer[..]).try_into().unwrap(),
            answers: &mut answers,
        };
        assert_eq!(try_records(&mut list), Ok(()));
    });
}

/// Each window has the records of its own writer, the same at both calls, and there are no two
/// groups in one window.
#[test]
fn gp100_card_records_are_those_of_the_writers() {
    p100_records(|records| {
        let groups: Vec<_> = Writer::all()
            .map(|writer| (writer, writer.group()))
            .collect();
        assert_eq!(groups.len(), 15);
        for (index, &(writer, group)) in groups.iter().enumerate() {
            let mut wanted = vec![0; group.bytes as usize];
            match writer {
                Writer::Perf(own) => records.perf.write(own, &mut wanted).unwrap(),
                Writer::Volt(own) => records.volt.write(own, &mut wanted).unwrap(),
                Writer::Clk(own) => records.clk(own, &mut wanted).unwrap(),
            }
            assert!(wanted.iter().any(|&byte| byte != 0), "{writer:?}");
            assert_eq!(written(&records, group).as_ref(), Ok(&wanted), "{writer:?}");
            assert_eq!(written(&records, group), Ok(wanted), "{writer:?}");
            for (_, other) in &groups[..index] {
                let ends = (group.offset + group.bytes, other.offset + other.bytes);
                assert!(
                    ends.0 <= other.offset || ends.1 <= group.offset,
                    "{writer:?}"
                );
            }
        }
        // The first sensor of the VBIOS is GPC0's: 1537 / 1024 mV and 400 mV.
        let first = records.board.calibration[0];
        assert_eq!((first.id, first.slope, first.intercept), (3, 1500, 400_000));
        assert_eq!(records.limits()[0], 0x3f);
        assert!(records.pins().iter().any(|&byte| byte != 0));
    });
}

#[test]
fn gp100_card_records_refuse_an_unknown_group() {
    p100_records(|records| {
        for good in Writer::all().map(Writer::group) {
            for bad in [
                Group { unit: 0x18, ..good },
                Group {
                    class: 0x7f,
                    ..good
                },
                Group {
                    offset: good.offset + 4,
                    ..good
                },
                Group {
                    bytes: good.bytes + 4,
                    ..good
                },
            ] {
                assert_eq!(written(&records, bad), Err(Error::Firmware), "{bad:?}");
            }
            // The right group with less room than it needs.
            let mut short = vec![0; good.bytes as usize - 4];
            let refused = records.write(good, &mut short);
            assert_eq!(refused, Err(Error::Firmware), "{good:?}");
        }
    });
}

#[test]
fn gp100_card_records_say_which_part_is_refused() {
    let refused = |change: &dyn Fn(&mut Image)| {
        let mut image = p100();
        change(&mut image);
        with(&image, &mut board_fixture::card(), |records| records.err())
    };
    let equation = |image: &mut Image, index, kind| {
        let at = idx::u32(&image.rom, fixture::PERF + VFE) as usize;
        image.rom[at + output(index)] = kind;
    };
    assert_eq!(refused(&|_| ()), None);

    // The limit of a rail that is a frequency.
    let limit = vbios::Error::Reference(Table::VoltRail, 0);
    assert_eq!(
        refused(&|image| equation(image, 1, 1)),
        Some(Refused::Table(limit))
    );
    // A virtual P-state that is not in use has a name.
    assert_eq!(
        refused(&|image| {
            perf_fixture::install_virtual_pstates(image, [3, 1, 0, 0xff], &[15, 15, 15, 0xff]);
        }),
        Some(Refused::Perf(perf::Refused::Named(6)))
    );
    // An equation of the voltage policy that is not a difference.
    assert_eq!(
        refused(&|image| equation(image, 5, 2)),
        Some(Refused::Volt(volt::Refused::EquationOutput(5)))
    );
    // P0 ends below a clock of a slave.
    assert_eq!(
        refused(&|image| {
            let mut p0 = clk_fixture::P0;
            p0[8].2 = 1079;
            clk_fixture::install(image, 15, &p0);
        }),
        Some(Refused::Clk(clk::Refused::Program(3)))
    );
    // Fuses of another revision.
    let mut card = board_fixture::card_of_revision(1);
    assert_eq!(
        with(&p100(), &mut card, |records| records.err()),
        Some(Refused::Fuses(VinError::Revision))
    );
}

/// One real card gets its list: its VBIOS has the checksum that the driver asks for, and all groups
/// have records. The files belong to that card and stay private: `GP100_BOARD_ROM` is its raw PROM
/// image, `GP100_FUSES` its fuse registers. A failed test prints no value.
#[test]
#[ignore = "needs the private VBIOS image and fuse words of one Tesla P100"]
fn gp100_card_records_take_a_real_card() {
    let image = board_fixture::private_file("GP100_BOARD_ROM");
    let checked = rom_validate::validate(&image, 0, 1, false, [0; 0x58]);
    assert!(checked.is_ok_and(|checked| checked.status == NvStatus::OK && checked.consumed != 0));

    let rom = Gp100Rom::new(&image).unwrap();
    let tables = Gp100Tables::from_rom(&rom).unwrap();
    let fuses = board_fixture::private_fuses("GP100_FUSES");
    let mut board = BoardParts::EMPTY;
    let records = CardRecords::new(&rom, &tables, &fuses, &mut board);
    let records = records.unwrap_or_else(|refused| panic!("{refused:?}"));
    let (mut buffer, mut answers) = (vec![0; BUFFER_BYTES], None);
    let mut list = StartList {
        records: &records,
        buffer: (&mut buffer[..]).try_into().unwrap(),
        answers: &mut answers,
    };
    assert_eq!(try_records(&mut list), Ok(()));
}
