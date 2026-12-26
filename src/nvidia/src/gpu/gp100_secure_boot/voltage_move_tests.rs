// SPDX-License-Identifier: MIT
extern crate std;
use super::{
    super::{
        card::{Card, PMC, VOLTAGE_AT_REST},
        PMC_ENABLE,
    },
    *,
};
use crate::gpu::{legacy_hal::pre_gsp_boot::NV_PMC_ENABLE_PMU_BIT, registers::RegisterIo};
use std::vec::Vec;

const PMU_OFF: (u32, u32) = (PMC_ENABLE, PMC & !NV_PMC_ENABLE_PMU_BIT);
const DUTY_REGISTER: u32 = 0x2_034c;
/// 806.25 mV and 800 mV.
const TOP: Highest = Highest { duty: 81, code: 64 };

fn settings(duty: u32, code: u32) -> Voltage {
    let mut settings = VOLTAGE_AT_REST;
    settings[DUTY] = duty;
    for (bit, line) in settings.iter_mut().skip(LINES).enumerate() {
        *line = 0x2000 | (code >> bit & 1) << 12;
    }
    settings
}

fn card(settings: &Voltage) -> Card {
    let mut card = Card::new();
    for ((register, _), value) in REGISTERS.into_iter().zip(settings) {
        card.set(register, *value);
    }
    // The pins follow.
    card.write32(LINE_UPDATE, 1).unwrap();
    card.writes.clear();
    card
}

/// The writes to both regulators, with the update of the lines.
fn regulator_writes(card: &Card) -> usize {
    card.writes_to(0x2_0000..0x2_1000) + card.writes_to(0xd600..0xd700)
}

#[test]
fn a_line_has_a_level_only_as_a_plain_output() {
    assert_eq!(code(&VOLTAGE_AT_REST), Some(85));
    assert_eq!(settings(59, 85), VOLTAGE_AT_REST);
    for (line, expected) in [
        (0x2000, Some(false)),
        (0x3000, Some(true)),
        (0xa000, Some(true)),
        (0xb000, Some(false)),
        (0x1000, None),
        (0x3040, None),
        (0x3080, None),
    ] {
        assert_eq!(level(line), expected, "{line:#x}");
        let mut settings = VOLTAGE_AT_REST;
        settings[LINES + 6] = line;
        let expected = expected.map(|level| 21 + 64 * u32::from(level));
        assert_eq!(code(&settings), expected, "{line:#x}");
    }
}

#[test]
fn both_regulators_go_back_and_no_code_on_the_way_is_a_higher_voltage() {
    let codes = [0, 64, 75, 84, 85, 127];
    for (duty, kept_duty) in [(59, 59), (81, 59), (59, 81)] {
        for (now_code, kept_code) in codes.iter().flat_map(|a| codes.map(|b| (*a, b))) {
            let mut state = settings(duty, now_code);
            let kept = settings(kept_duty, kept_code);
            let mut card = card(&state);
            // What is no setting stays.
            card.set(0xd610, card.get(0xd610) | 1 << 20);
            assert_eq!(put_back(&mut card, &kept), Ok(()));
            assert_eq!(voltage::words(&mut card), kept);
            assert_eq!(card.get(0xd610) >> 20, 1);
            assert_eq!(card.note_values(note::VOLTAGE_BACK), [0]);

            let stopped = card.position(PMU_OFF);
            let mut order = Vec::new();
            for (at, (register, value)) in card.writes.iter().enumerate() {
                let mut entries = REGISTERS.iter().enumerate();
                let Some((index, entry)) = entries.find(|(_, entry)| entry.0 == *register) else {
                    continue;
                };
                assert!(at > stopped);
                state[index] = value & entry.1;
                assert!(code(&state).unwrap() >= now_code.min(kept_code));
                order.push(index >= LINES);
            }
            order.dedup();
            // The rail that comes down goes first. One that is right is left alone.
            let lines_first = now_code < kept_code;
            let mut expected = [lines_first, !lines_first].to_vec();
            expected.retain(|lines| match lines {
                true => now_code != kept_code,
                false => duty != kept_duty,
            });
            assert_eq!(order, expected);
            let update = usize::from(now_code != kept_code);
            assert_eq!(card.writes_to(LINE_UPDATE..LINE_UPDATE + 4), update);
            if duty != kept_duty {
                card.position((DUTY_REGISTER, DUTY_UPDATE | kept_duty));
            }
        }
    }
}

#[test]
fn the_regulators_are_left_alone_while_the_pmu_cannot_be_stopped() {
    let kept = settings(59, 85);
    let mut card = card(&settings(81, 64));
    card.pmu_stays_on = true;
    let failed = Err((Error::Fault, Err(Error::Fault)));
    assert_eq!(put_back(&mut card, &kept), failed);
    assert_eq!(regulator_writes(&card), 0);
    assert_ne!(card.note_values(note::VOLTAGE_BACK), [0]);
}

#[test]
fn what_did_not_read_is_never_written() {
    for index in 0..REGISTERS.len() {
        let mut kept = settings(59, 85);
        kept[index] = UNREADABLE;
        let mut card = card(&settings(81, 64));
        let refused = Err((Error::Unreadable, Ok(())));
        assert_eq!(put_back(&mut card, &kept), refused);
        assert_eq!(regulator_writes(&card), 0);
    }
}

#[test]
fn one_failed_write_does_not_keep_the_rest_from_going_back() {
    let kept = settings(59, 85);
    let duty = (DUTY_REGISTER, DUTY_UPDATE | 59);
    // A duty, a line, and the update, without which the pins do not follow.
    for (index, refused) in [
        (DUTY, duty),
        (LINES, (0xd610, 0x3000)),
        (usize::MAX, (LINE_UPDATE, 1)),
    ] {
        let mut card = card(&settings(81, 64));
        card.refused = Some(refused);
        let failed = Err((Error::Voltage, Ok(())));
        assert_eq!(put_back(&mut card, &kept), failed);
        let now = voltage::words(&mut card);
        for (at, (now, kept)) in now.iter().zip(&kept).enumerate() {
            assert_eq!(now == kept, at != index);
        }
        assert_ne!(card.note_values(note::VOLTAGE_BACK), [0]);
    }
    // The card is gone from one of the writes on.
    let gone = Error::Unreadable;
    for (goes_with, stopped) in [(PMU_OFF, Err(gone)), (duty, Ok(()))] {
        let mut card = card(&settings(81, 64));
        card.goes_with = Some(goes_with);
        assert_eq!(put_back(&mut card, &kept), Err((gone, stopped)));
    }
}

#[test]
fn a_line_that_fails_never_leaves_a_higher_voltage() {
    let number = |code: u32| settings(59, code);
    for (now, kept) in [(63, 64), (0, 127), (21, 106), (106, 21), (127, 0)] {
        for (line, (register, _)) in REGISTERS.into_iter().enumerate().skip(LINES) {
            let mut card = card(&number(now));
            // The write of this line fails. It keeps the bit that shows the pin.
            let pin = card.get(register) & LINE_PIN;
            card.refused = Some((register, number(kept)[line] | pin));
            let went_back = put_back(&mut card, &number(kept)).is_ok();
            card.refused = None;
            let left = code(&voltage::words(&mut card)).unwrap();
            assert!(left >= now.min(kept), "{now} {kept} {left}");
            assert_eq!(went_back, left == kept);
            assert_eq!(went_back, number(now)[line] == number(kept)[line]);
        }
    }
}

#[test]
fn a_line_is_tried_twice_and_no_bad_answer_is_written() {
    // A line that lowers the voltage and one that raises it.
    let kept = settings(59, 85);
    for register in [0xd610, 0xd614] {
        // Two of the bad answers are for the reading before the first write.
        for (times, back) in [(3, true), (4, false)] {
            let mut card = card(&settings(59, 10));
            card.bad_reads = Some((register, 0xbadf_1100, times));
            assert_eq!(put_back(&mut card, &kept).is_ok(), back, "{register:#x}");
            assert_eq!(card.writes_to(register..register + 4), usize::from(back));
            assert_eq!(code(&voltage::words(&mut card)) == Some(85), back);
        }
    }
}

#[test]
fn the_update_is_tried_twice_and_no_bad_answer_is_written() {
    let kept = settings(59, 85);
    for (times, back) in [(1, true), (2, false)] {
        let mut card = card(&settings(59, 64));
        card.bad_reads = Some((LINE_UPDATE, 0xbadf_1100, times));
        assert_eq!(put_back(&mut card, &kept).is_ok(), back);
        let updates = card.writes_to(LINE_UPDATE..LINE_UPDATE + 4);
        assert_eq!(updates, usize::from(back));
        assert_eq!(card.get(LINE_UPDATE), 1);
    }
}

#[test]
fn a_move_may_use_every_voltage_up_to_the_highest() {
    let kept = VOLTAGE_AT_REST;
    for (duty, code) in [(59, 85), (81, 64), (81, 85), (59, 64), (0, 127)] {
        let mut card = card(&settings(duty, code));
        assert_eq!(check(&mut card, &kept, TOP), Ok(()));
        assert!(card.writes.is_empty() && card.notes.is_empty());
    }
}

#[test]
fn a_move_that_goes_too_far_is_taken_back() {
    let kept = settings(60, 84);
    let within = settings(70, 75);
    let too_high = [(DUTY, settings(82, 75)), (LINES + 6, settings(70, 63))];
    // One step above the highest voltage, or a setting that no move changes.
    let changed = [
        (0, 1),
        (1, 1),
        (2, 1),
        (4, 1 << 13),
        (9, 1 << 6),
        (10, 1 << 15),
    ]
    .map(|(index, bit)| {
        let mut settings = within;
        settings[index] ^= bit;
        (index, settings)
    });
    for (index, now) in too_high.into_iter().chain(changed) {
        let mut card = card(&now);
        let mut words = now.to_vec();
        let taken_back = Err((Error::Voltage, Ok(())));
        assert_eq!(check(&mut card, &kept, TOP), taken_back);
        assert_eq!(voltage::words(&mut card), kept);
        card.position(PMU_OFF);
        // The settings, then the PMU's reset.
        let notes = card.note_values(note::VOLTAGE_CHANGED);
        assert_eq!(notes.split_last(), Some((&0, &words[..])));
        assert_eq!(card.note_values(note::VOLTAGE_BACK), [0]);

        // A single reading does not count.
        let mut card = self::card(&within);
        let register = REGISTERS[index].0;
        // 63 differs from 75 in more lines than the one that makes it too high.
        words[index] = if index == LINES + 6 {
            0x2000
        } else {
            now[index]
        };
        card.bad_reads = Some((register, words[index], 1));
        assert_eq!(check(&mut card, &kept, TOP), Ok(()));
        assert!(card.writes.is_empty() && card.notes.is_empty());
    }
}

#[test]
fn a_register_that_does_not_read_is_no_change() {
    let kept = settings(60, 84);
    let within = settings(70, 75);
    // The register reads again after one comparison, after both, and never.
    for (times, back) in [(2, None), (4, Some(true)), (usize::MAX, Some(false))] {
        for register in [DUTY_REGISTER, 0xd610] {
            let mut card = card(&within);
            card.bad_reads = Some((register, 0xbadf_1100, times));
            let result = check(&mut card, &kept, TOP);
            let Some(back) = back else {
                assert_eq!(result, Ok(()));
                assert!(card.writes.is_empty() && card.notes.is_empty());
                continue;
            };
            assert_eq!(result, Err((Error::Unreadable, Ok(()))));
            assert!(card.note_values(note::VOLTAGE_CHANGED).is_empty());
            assert_eq!(card.note_values(note::VOLTAGE_BACK) == [0], back);
            // A duty is written without a look at it. A line has other bits, so it is not.
            card.bad_reads = None;
            let same = voltage::words(&mut card) == kept;
            assert_eq!(same, back || register == DUTY_REGISTER);
        }
    }
    // Another setting did change.
    let mut card = card(&settings(70, 63));
    card.bad_reads = Some((0x2_0348, 0xbadf_1100, 4));
    let taken_back = Err((Error::Voltage, Ok(())));
    assert_eq!(check(&mut card, &kept, TOP), taken_back);
    assert_eq!(voltage::words(&mut card), kept);
}

#[test]
fn a_change_is_reported_when_the_way_back_fails_too() {
    let kept = settings(59, 85);
    let mut card = card(&settings(82, 75));
    card.pmu_stays_on = true;
    let failed = Err((Error::Voltage, Err(Error::Fault)));
    assert_eq!(check(&mut card, &kept, TOP), failed);
    assert_eq!(regulator_writes(&card), 0);
    let notes = card.note_values(note::VOLTAGE_CHANGED);
    assert_ne!(notes.last(), Some(&0));
    assert_ne!(card.note_values(note::VOLTAGE_BACK), [0]);
}
