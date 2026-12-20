extern crate std;
use super::*;
use crate::gpu::{
    gp100_ladder::{Hub, Perf},
    gp100_replay::{self, crc32, ImageError, IMAGE_ENTRIES, IMAGE_MAGIC_V2, RECORD_HEADER_BYTES},
};
use core::cell::Cell;
use std::{vec, vec::Vec};

const CARD_0A: Option<(u16, u8, u8, u8)> = Some((0, 0x0a, 0, 0));
const CARD_09: Option<(u16, u8, u8, u8)> = Some((0, 0x09, 0, 0));
/// Tesla P100 PCIe 16 GB, the board the ladders were made on.
const P100_16GB: (u16, u16) = (0x10de, 0x15f8);
const ALL_AUTO: Settings = Settings {
    rtos: AUTO,
    step: AUTO,
    perf: AUTO,
    hub: AUTO,
};
/// What the test script passes today.
const FOUR: Settings = Settings {
    rtos: 4,
    step: 15,
    perf: 1,
    hub: 1,
};

const fn of(rtos: u32, step: u32, perf: u32, hub: u32) -> Settings {
    Settings {
        rtos,
        step,
        perf,
        hub,
    }
}

/// A well-formed v2 image with every record zero (no recorded bytes).
fn image() -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&IMAGE_MAGIC_V2);
    out.extend_from_slice(&(IMAGE_ENTRIES.len() as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    for entry in IMAGE_ENTRIES {
        let crc = crc32(&vec![0u8; entry.size as usize]);
        out.extend_from_slice(&[entry.stock, entry.kind, entry.unit, entry.id]);
        for value in [entry.offset, entry.size, crc, 0] {
            out.extend_from_slice(&value.to_le_bytes());
        }
    }
    let total = out.len() as u32;
    out[12..16].copy_from_slice(&total.to_le_bytes());
    out
}

/// Both checks as `adapter_start` runs them (card first, the file only for a card with a plan).
fn check(
    address: Option<(u16, u8, u8, u8)>,
    plan_top: u32,
    file: Result<&[u8], i32>,
) -> Result<(), Refusal> {
    check_card(address, P100_16GB, plan_top)?;
    check_image(file)
}

#[test]
fn synthetic_image_passes_the_step_check() {
    assert!(gp100_replay::Image::parse(&image()).is_ok());
}

#[test]
fn plan_is_the_four_parameters() {
    assert_eq!(Settings::PLAN, FOUR);
    // What `RtosStorage::allocate` and `Rtos::arm` make of them: mode 4, the ladder step with
    // the plan, held until teardown, the host divider raised.
    assert_eq!(Settings::PLAN.rtos, 4);
    let steps = gp100_replay::steps(Settings::PLAN.step).unwrap();
    assert_eq!(steps.point, gp100_replay::LADDER_POINT);
    assert!(steps.needs_image());
    assert_eq!(
        Perf::from_parameter(Settings::PLAN.perf),
        Some(Perf::UntilTeardown)
    );
    assert_eq!(Hub::from_parameter(Settings::PLAN.hub), Some(Hub::On));
    assert_eq!(Settings::OFF, ALL_AUTO.explicit());
}

/// (a) A plain load on a card with a valid file resolves to exactly the explicit four.
#[test]
fn auto_with_valid_file_is_the_explicit_four() {
    let bytes = image();
    for card in [CARD_0A, CARD_09] {
        for plan_top in [0, 1] {
            let auto = choose(ALL_AUTO, || check(card, plan_top, Ok(bytes.as_slice())));
            assert_eq!(auto, Choice::Plan);
            let explicit = choose(FOUR, || panic!("an explicit load runs no check"));
            assert_eq!(explicit, Choice::Given(FOUR));
            assert_eq!(auto.settings(), explicit.settings());
            assert_eq!(auto.note(), 1);
        }
    }
}

/// (b) A plain load without a valid file resolves to no plan (today's default).
#[test]
fn auto_without_valid_file_is_no_plan() {
    let good = image();
    let mut bad_crc = good.clone();
    // The first record's CRC word, one bit off.
    bad_crc[gp100_replay::IMAGE_HEADER_BYTES + 12] ^= 1;
    let mut truncated = good.clone();
    truncated.pop();
    let mut wrong_magic = good.clone();
    wrong_magic[7] = b'9';
    let cases: [(Option<(u16, u8, u8, u8)>, u32, Result<&[u8], i32>, Refusal); 9] = [
        (CARD_0A, 0, Err(-2), Refusal::new(Why::File, -2i32 as u32)),
        (CARD_09, 0, Err(-12), Refusal::new(Why::File, -12i32 as u32)),
        (
            CARD_0A,
            0,
            Ok(bad_crc.as_slice()),
            Refusal::new(Why::Image, ImageError::Crc.code()),
        ),
        (
            CARD_0A,
            0,
            Ok(truncated.as_slice()),
            Refusal::new(Why::Image, ImageError::Length.code()),
        ),
        (
            CARD_0A,
            0,
            Ok(wrong_magic.as_slice()),
            Refusal::new(Why::Image, ImageError::Magic.code()),
        ),
        (
            CARD_0A,
            0,
            Ok(&[][..]),
            Refusal::new(Why::Image, ImageError::Magic.code()),
        ),
        // Any other card: no plan, whatever file it has.
        (
            Some((0, 0x0b, 0, 0)),
            0,
            Ok(good.as_slice()),
            Refusal::new(Why::Card, 0x0b00),
        ),
        (
            Some((1, 0x0a, 0, 0)),
            0,
            Ok(good.as_slice()),
            Refusal::new(Why::Card, 0x1_0a00),
        ),
        (None, 0, Ok(good.as_slice()), Refusal::new(Why::Address, 0)),
    ];
    for (card, plan_top, file, refusal) in cases {
        let choice = choose(ALL_AUTO, || check(card, plan_top, file));
        assert_eq!(choice, Choice::Boot(refusal));
        assert_eq!(choice.settings(), Settings::OFF);
        assert_eq!(choice.note(), 0x100 + refusal.why as u32);
    }
    // A function other than 0 at a card's bus has no plan either.
    assert_eq!(
        check_card(Some((0, 0x0a, 0, 1)), P100_16GB, 0),
        Err(Refusal::new(Why::Card, 0x0a01))
    );
    // A refused gp100_pmu_plan_top: no plan (with the four given it sends nothing either).
    let choice = choose(ALL_AUTO, || check(CARD_0A, 2, Ok(good.as_slice())));
    assert_eq!(choice, Choice::Boot(Refusal::new(Why::PlanTop, 2)));
    assert_eq!(choice.settings(), Settings::OFF);
}

/// `gp100_pmu_ladder=1` withholds every recorded per-card table, also at an address that
/// matches a recorded card (a PCI address is not a card identity: bus 02 on another board is
/// another physical card). 0 keeps the recorded tables; any other value is refused.
#[test]
fn ladder_parameter_withholds_recorded_tables() {
    let bytes = image();
    const CARD_02: Option<(u16, u8, u8, u8)> = Some((0, 0x02, 0, 0));
    // Recorded tables allowed: bus 02 gets a plan at its recorded address (existing behaviour).
    assert_eq!(check_card(CARD_02, P100_16GB, 0), Ok(()));
    assert_eq!(
        choose(ALL_AUTO, || check(CARD_02, 0, Ok(bytes.as_slice()))),
        Choice::Plan
    );
    // Withheld: no plan at any recorded address, and no file is requested.
    for (card, packed) in [(CARD_02, 0x0200), (CARD_0A, 0x0a00), (CARD_09, 0x0900)] {
        assert_eq!(
            check_card_with_ladder(card, P100_16GB, 0, 1),
            Err(Refusal::new(Why::LadderOff, packed))
        );
        let requested = Cell::new(false);
        let choice = choose(ALL_AUTO, || {
            check_card_with_ladder(card, P100_16GB, 0, 1)?;
            requested.set(true);
            check_image(Ok(bytes.as_slice()))
        });
        assert_eq!(choice, Choice::Boot(Refusal::new(Why::LadderOff, packed)));
        assert_eq!(choice.settings(), Settings::OFF);
        assert_eq!(choice.note(), 0x100 + Why::LadderOff as u32);
        assert!(!requested.get());
    }
    // An unknown value is refused as such; an unknown address still reads as no plan.
    assert_eq!(
        check_card_with_ladder(CARD_0A, P100_16GB, 0, 2),
        Err(Refusal::new(Why::LadderValue, 2))
    );
    assert_eq!(
        check_card_with_ladder(Some((0, 0x03, 0, 0)), P100_16GB, 0, 0),
        Err(Refusal::new(Why::Card, 0x0300))
    );
    // Another board is still refused as a board, before the ladder value.
    assert_eq!(
        check_card_with_ladder(CARD_0A, (0x10de, 0x15f7), 0, 1),
        Err(Refusal::new(Why::Board, 0x10de_15f7))
    );
}

/// The card is checked before the file: no file is requested for a card without a plan.
#[test]
fn card_checked_first() {
    let requested = Cell::new(false);
    let choice = choose(ALL_AUTO, || {
        check_card(Some((0, 0x0b, 0, 0)), P100_16GB, 0)?;
        requested.set(true);
        check_image(Err(-2))
    });
    assert_eq!(choice.settings(), Settings::OFF);
    assert!(!requested.get());
}

/// (c) An explicit 0 switches the plan off even with a valid file; any parameter given turns
/// the automatic choice off and every value means what it meant before.
#[test]
fn explicit_zero_is_off_with_valid_file() {
    let bytes = image();
    let ran = Cell::new(0u32);
    let valid = || {
        ran.set(ran.get() + 1);
        check(CARD_0A, 0, Ok(bytes.as_slice()))
    };
    for given in [
        of(0, AUTO, AUTO, AUTO),
        of(AUTO, 0, AUTO, AUTO),
        of(AUTO, AUTO, 0, AUTO),
        of(AUTO, AUTO, AUTO, 0),
        Settings::OFF,
    ] {
        let choice = choose(given, valid);
        assert_eq!(choice, Choice::Given(Settings::OFF));
        assert_eq!(choice.settings(), Settings::OFF);
        assert_eq!(choice.note(), 0);
    }
    // Partial sets keep their old meaning (the others 0), never the plan's values.
    assert_eq!(
        choose(of(4, AUTO, AUTO, AUTO), valid).settings(),
        of(4, 0, 0, 0)
    );
    assert_eq!(choose(of(4, 15, 1, 0), valid).settings(), of(4, 15, 1, 0));
    assert_eq!(choose(of(4, 15, 2, 1), valid).settings(), of(4, 15, 2, 1));
    // Out-of-range values stay as given, so they are refused where they were before.
    assert_eq!(
        choose(of(5, AUTO, AUTO, AUTO), valid).settings(),
        of(5, 0, 0, 0)
    );
    assert_eq!(ran.get(), 0);
}

#[test]
fn record_header_size_is_the_builders() {
    // `image` writes four header bytes and four words per record.
    assert_eq!(RECORD_HEADER_BYTES, 4 + 4 * 4);
}

/// Another board at either ladder address (the 12 GB PCIe board, the SXM2 module, unreadable
/// ids): no plan, before the file is requested; ours passes.
#[test]
fn other_boards_get_no_plan() {
    for (ids, detail) in [
        ((0x10de, 0x15f7), 0x10de_15f7),
        ((0x10de, 0x15f9), 0x10de_15f9),
        ((0, 0), 0),
    ] {
        for card in [CARD_0A, CARD_09] {
            let requested = Cell::new(false);
            let choice = choose(ALL_AUTO, || {
                check_card(card, ids, 0)?;
                requested.set(true);
                check_image(Err(-2))
            });
            assert_eq!(choice, Choice::Boot(Refusal::new(Why::Board, detail)));
            assert_eq!(choice.settings(), Settings::OFF);
            assert!(!requested.get());
        }
    }
    assert_eq!(check_card(CARD_0A, P100_16GB, 0), Ok(()));
    assert_eq!(check_card(CARD_09, P100_16GB, 0), Ok(()));
}
