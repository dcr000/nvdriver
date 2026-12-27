// SPDX-License-Identifier: MIT
extern crate std;
use super::{
    super::{
        card::{with_start_and_list, with_transport, Card, Wrong, CURVE_POINTS, FECS, VRAM},
        check_in_use,
        memory::{Layout, SURFACE_BYTES},
        stop, take_messages, AcrImage, ContextSizes, Session, Stage,
    },
    *,
};
use crate::gpu::{
    pmu_fbq::{MSGQ_HEAD, MSGQ_TAIL},
    registers::RegisterIo,
};
use std::{boxed::Box, cell::Cell, vec, vec::Vec};

/// The requests of every start, before the list.
const EARLIER: usize = 3;
const LIMIT_SLOTS: u32 = 3;
const PINS: u32 = 0x0302_0120;

/// NVIDIA's number, unit, function, the first two parameters, size, and the room behind it.
const SENT: [(u32, u8, u8, u32, u8, u32, u32); 28] = [
    (1, 0x13, 0, 0x1c, 0, 0x14, 1056),
    (2, 0x13, 0, 0x1b, 0, 0x14, 272),
    (3, 0x13, 0, 0x19, 0, 0x14, 480),
    (4, 0x13, 0, 0x1a, 0, 0x14, 272),
    (16, 0x18, 4, PINS, 4, 0xd4, 0),
    (17, 0x0e, 0, 0x13, 0, 0x14, 0x40),
    (18, 0x0e, 0, 0x12, 0, 0x14, 0x50),
    (19, 0x0e, 0, 0x14, 0, 0x14, 0x20),
    (20, 0x0e, 3, 0, 0, 0x10, 0),
    (21, 0x0e, 4, 0, 0, 0x18, 0),
    (22, 0x0e, 4, 0, 1, 0x18, 0),
    (23, 0x14, 6, 0, 0, 0x1c, 0),
    (25, 0x14, 0, 0x22, 0, 0x14, 32),
    (26, 0x14, 0, 0x23, 0, 0x14, 48),
    (28, 0x14, 0x0a, 1, 0, 0x14, 0),
    (29, 0x14, 4, 1, 0, 0x14, 0),
    (30, 0x0d, 0, 1, 0, 0x14, 400),
    (31, 0x0d, 0, 2, 0, 0x14, 176),
    (32, 0x0d, 0, 3, 0, 0x14, 64),
    (33, 0x0d, 0, 4, 0, 0x14, 64),
    (34, 0x0d, 0, 5, 0, 0x14, 272),
    (35, 0x0d, 0x0a, 2, 0x18, 0x20, 0),
    (36, 0x0d, 0x0a, 4, 4, 0x20, 0),
    (37, 0x0d, 0, 6, 0, 0x14, 224),
    (38, 0x13, 2, 1, 0, 0x14, 0),
    (40, 0x13, 0x0d, LIMIT_SLOTS, 5, 0x214, 0),
    (41, 0x13, 0x0e, 0, 0, 0x54, 0),
    (42, 0x0d, 0, 0x105, 0, 0x14, 272),
];

/// How many requests the PMU has once it got the one with NVIDIA's `number`.
fn sent_with(number: u32) -> usize {
    let position = SENT.iter().position(|sent| sent.0 == number);
    EARLIER + position.unwrap() + 1
}

/// A board with made-up records.
struct Board {
    pins: [u8; PIN_BYTES],
    limits: [u8; LIMIT_BYTES],
    /// It has no records for this unit and class.
    lacks: Option<(u8, u8)>,
    /// How often `write` was called.
    written: Cell<usize>,
}

impl Board {
    fn new() -> Self {
        let mut limits = [0; LIMIT_BYTES];
        for (at, byte) in limits.iter_mut().enumerate() {
            *byte = (at % 251 + 1) as u8;
        }
        limits[..4].copy_from_slice(&LIMIT_SLOTS.to_le_bytes());
        Self {
            pins: core::array::from_fn(|at| at as u8 + 1),
            limits,
            lacks: None,
            written: Cell::new(0),
        }
    }
}

fn content(group: Group) -> Vec<u8> {
    let bytes = 0..group.bytes;
    let mark = u32::from(group.class ^ group.unit << 3);
    let mut content: Vec<u8> = bytes.map(|at| (at / 7 + mark) as u8).collect();
    content[..4].copy_from_slice(&[5, 0xff, group.class, 8]);
    content
}

impl Records for Board {
    fn write(&self, group: Group, window: &mut [u8]) -> Result<(), Error> {
        assert!(window.iter().all(|byte| *byte == 0));
        if self.lacks == Some((group.unit, group.class)) {
            return Err(Error::Firmware);
        }
        window.copy_from_slice(&content(group));
        self.written.set(self.written.get() + 1);
        Ok(())
    }
    fn pins(&self) -> &[u8; PIN_BYTES] {
        &self.pins
    }
    fn limits(&self) -> &[u8; LIMIT_BYTES] {
        &self.limits
    }
}

/// Runs a start with the list, then `then`. What the caller has after it: answers and buffer.
fn with_list(
    card: &mut Card,
    board: &Board,
    then: impl FnOnce(&mut Card, &mut Session, AcrImage<'_>, Result<ContextSizes, Error>),
) -> (Option<Answers>, Vec<u8>) {
    let mut buffer: Box<[u8; BUFFER_BYTES]> = vec![0xee; BUFFER_BYTES].try_into().unwrap();
    // Of an earlier start.
    let mut answers = Some(Answers::default());
    let list = StartList {
        records: board,
        buffer: &mut buffer,
        answers: &mut answers,
    };
    let mut session = Session::default();
    with_start_and_list(card, &mut session, Some(list), |_| Ok(()), then);
    (answers, buffer.to_vec())
}

fn groups() -> impl Iterator<Item = Group> {
    LIST.into_iter().filter_map(|(_, step)| match step {
        Step::Records(group, _) => Some(group),
        _ => None,
    })
}

#[test]
fn the_firmware_gets_nvidias_requests_in_nvidias_order() {
    let mut card = Card::new();
    let board = Board::new();
    let (answers, _) = with_list(&mut card, &board, |card, session, unload, result| {
        assert!(result.is_ok());
        let sent =
            SENT.map(|(_, unit, function, first, second, ..)| (unit, function, first, second));
        assert_eq!(card.requests[EARLIER..], sent);
        let notes = SENT.map(|(number, unit, function, ..)| {
            number << 16 | u32::from(unit) << 8 | u32::from(function)
        });
        assert_eq!(card.note_values(note::LIST_REQUEST), notes);
        assert_eq!(card.note_values(note::LIST_STATUS), [0; SENT.len()]);
        // Every answer was a whole one.
        let copies = [2; EARLIER + SENT.len()];
        assert_eq!(card.note_values(note::REPLY_COPY), copies);
        assert_eq!(card.note_values(note::PMU_EVENT), []);
        for (words, (number, .., bytes, room)) in card.request_words[EARLIER..].iter().zip(SENT) {
            assert_eq!(words[0], (bytes + room + 0x17) & !3, "{number}");
            // Nothing follows the parameters.
            let end = 1 + bytes as usize / 4;
            assert!(words[end..].iter().all(|word| *word == 0), "{number}");
        }
        // FECS and GPCCS start after it, and the firmware runs on.
        let last = (0x10_a4a4, card.requests.len() as u32 % 16);
        let last = card.writes.iter().rposition(|write| *write == last);
        assert!(last.unwrap() < card.position((FECS + 0x130, 2)));
        assert!(card.pmu_live);
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert!(!session.distrusted());
        assert_eq!(card.requests.len(), EARLIER + SENT.len());
        assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
        // NVIDIA's voltage, fan and clock registers, and the voltage lines.
        for registers in [0x2_0000..0x2_1000, 0x13_0000..0x13_8000, 0xd600..0xd700] {
            assert_eq!(card.writes_to(registers), 0);
        }
    });
    let voltage_uv = [668_750, 675_000];
    let limits = [
        RailLimits {
            warm_uv: 1_068_750,
            lowest_uv: 650_000,
            highest_uv: 1_125_000,
        },
        RailLimits {
            warm_uv: 1_062_500,
            lowest_uv: 656_250,
            highest_uv: 1_125_000,
        },
    ];
    assert_eq!(answers, Some(Answers { voltage_uv, limits }));
    let notes = card.note_values(note::LIST_VOLTAGE);
    assert_eq!(notes[..2], voltage_uv);
    assert_eq!(notes[2..], card.limits_uv);
}

#[test]
fn the_board_is_described_as_the_caller_says() {
    let mut card = Card::new();
    let board = Board::new();
    let (_, buffer) = with_list(&mut card, &board, |card, _, _, result| {
        assert!(result.is_ok());
        let bytes = |number: u32| -> Vec<u8> {
            let words = card.request_words[sent_with(number) - 1][1..].iter();
            words.flat_map(|word| word.to_le_bytes()).collect()
        };
        // 32 lines, then three bytes for each of them.
        let pins = bytes(16);
        assert_eq!(pins[0x10], 32);
        assert_eq!(pins[0x11..0x71], board.pins);
        assert!(pins[0x71..].iter().all(|byte| *byte == 0));
        // The limits are asked for with the mask of their equations.
        assert_eq!(bytes(40)[0x10..0x214], board.limits);
        let asked = bytes(41);
        assert_eq!(asked[0x50..0x54], board.limits[..4]);
        assert!(asked[0x10..0x50].iter().all(|byte| *byte == 0));

        // Each group was complete in the surface before its request.
        let surface = Layout::new(VRAM, &[]).unwrap().surface();
        let sets = SENT.iter().filter(|sent| sent.2 == 0 && sent.0 != 42);
        assert_eq!(sets.clone().count(), groups().count());
        for (sent, group) in sets.zip(groups()) {
            let (number, unit, _, class, ..) = *sent;
            let found = (group.unit, u32::from(group.class));
            assert_eq!(found, (unit, class), "{number}");
            let start = surface + u64::from(group.offset);
            assert!(card.holds(start, &content(group)), "{number}");
            let window = start..start + u64::from(group.bytes);
            let last = card.stores.iter().rposition(|at| window.contains(at));
            let request = card.stores_before[sent_with(number) - 1];
            assert!(last.unwrap() < request, "{number}");
        }
    });
    // Once to try them, once for the request.
    assert_eq!(board.written.get(), 2 * groups().count());
    // The curve has the header of the points, and what the firmware wrote.
    let points = groups().find(|group| (group.unit, group.class) == (0x0d, 5));
    assert_eq!(buffer[..0x108], content(points.unwrap())[..0x108]);
    for point in 0..CURVE_POINTS {
        let at = 0x110 + point as usize * 0xa0;
        assert_eq!(idx::u32(&buffer, at + 0x0c), 0);
        assert_eq!(idx::u32(&buffer, at + 0x10), 700_000 + point);
    }
    let end = 0x110 + CURVE_POINTS as usize * 0xa0;
    assert!(buffer[end..CURVE_BYTES].iter().all(|byte| *byte == 0));
}

#[test]
fn the_windows_do_not_overlap() {
    let curve = CLK_VF_POINT_STATUS_OFFSET as u32;
    let mut windows: Vec<_> = groups().map(|group| (group.offset, group.bytes)).collect();
    windows.push((curve, CURVE_BYTES as u32));
    windows.sort_unstable();
    // The queues and the surface's own address.
    let mut free = 0x1_0608;
    for (offset, bytes) in windows {
        assert!(offset >= free && offset % 4 == 0 && bytes % 4 == 0);
        assert!(bytes as usize <= CURVE_BYTES);
        free = offset + bytes;
    }
    assert!(u64::from(free) <= SURFACE_BYTES);
}

/// The start fails in the list, after `sent` requests, and everything is taken back.
fn assert_fails(mut card: Card, board: &Board, error: Error, sent: usize) {
    let wrong = card.wrong;
    let (answers, _) = with_list(&mut card, board, |card, session, unload, result| {
        assert_eq!(result, Err(error), "{wrong:?}");
        assert_eq!(card.requests.len(), sent, "{wrong:?}");
        let failed = card.note_values(note::FAILED_STAGE);
        assert_eq!(failed, [Stage::StartList as u32], "{wrong:?}");
        assert!(!card.pmu_live && !card.protected());
        assert!(!session.still_protected() && session.distrusted());
        let changed = error == Error::Voltage;
        assert_eq!(session.voltage_changed(), changed);
        let failures = card.note_values(note::STOP_FAILURES);
        assert_eq!(failures, [u32::from(changed) << 6], "{wrong:?}");
        // Neither FECS nor GPCCS ran.
        assert!(!card.writes.contains(&(FECS + 0x130, 2)));
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert_eq!(card.requests.len(), sent, "{wrong:?}");
    });
    assert_eq!(answers, None, "{wrong:?}");
}

#[test]
fn the_first_odd_answer_ends_the_list_and_the_start() {
    type Fault = fn(usize) -> Wrong;
    let cases: [(Fault, u32, Error); 15] = [
        (Wrong::NoReply, 1, Error::Timeout),
        (Wrong::Refuses, 1, Error::PmuFirmware),
        (Wrong::Short, 1, Error::PmuFirmware),
        (Wrong::Refuses, 16, Error::PmuFirmware),
        (Wrong::Halts, 20, Error::PmuFirmware),
        (Wrong::VoltageAt, 20, Error::Voltage),
        (Wrong::Refuses, 22, Error::PmuFirmware),
        (Wrong::Short, 22, Error::PmuFirmware),
        (Wrong::VoltageAt, 35, Error::Voltage),
        (Wrong::Event, 38, Error::PmuFirmware),
        (Wrong::Refuses, 41, Error::PmuFirmware),
        (Wrong::NoReply, 42, Error::Timeout),
        (Wrong::Short, 42, Error::PmuFirmware),
        (Wrong::Event, 42, Error::PmuFirmware),
        (Wrong::VoltageAt, 42, Error::Voltage),
    ];
    for (wrong, number, error) in cases {
        let sent = sent_with(number);
        let card = Card::with(wrong(sent - 1));
        assert_fails(card, &Board::new(), error, sent);
    }
}

#[test]
fn an_impossible_voltage_ends_the_list() {
    for (rail, uv) in [(0, 0), (0, 2_000_000), (1, 6_250), (1, u32::MAX)] {
        let mut card = Card::new();
        card.rails_uv[rail] = uv;
        let number = 21 + rail as u32;
        assert_fails(card, &Board::new(), Error::PmuFirmware, sent_with(number));
    }
    // Missing, too high, and a lowest voltage above one of the others.
    for (limit, uv) in [
        (0, 0),
        (2, 2_000_000),
        (4, 0),
        (1, 1_075_000),
        (0, 643_750),
        (5, 650_000),
    ] {
        let mut card = Card::new();
        card.limits_uv[limit] = uv;
        assert_fails(card, &Board::new(), Error::PmuFirmware, sent_with(41));
    }
}

#[test]
fn a_curve_with_another_header_is_refused() {
    let mut card = Card::new();
    card.other_curve = true;
    assert_fails(card, &Board::new(), Error::PmuFirmware, sent_with(42));
}

/// The firmware sends the event by itself once it evaluates the board's equations. With 14 of them
/// and the answer the queue is as full as it gets.
#[test]
fn the_event_of_the_equations_does_not_disturb_an_answer() {
    let undisturbed = with_list(&mut Card::new(), &Board::new(), |_, _, _, result| {
        assert!(result.is_ok());
    });
    let requests = [38, 40, 41, 42].map(|number| sent_with(number) - 1);
    let mut cases: Vec<Vec<(usize, u32)>> = Vec::new();
    cases.extend(requests.map(|request| vec![(request, 0x1301)]));
    cases.push(requests.map(|request| (request, 0x1301)).into());
    cases.push(vec![(requests[2], 0x1301); 14]);
    for events in cases {
        let mut card = Card::new();
        card.events = events.clone();
        let found = with_list(&mut card, &Board::new(), |card, session, unload, result| {
            assert!(result.is_ok(), "{events:?}");
            assert_eq!(card.requests.len(), EARLIER + SENT.len());
            let noted = vec![0x1301; events.len()];
            assert_eq!(card.note_values(note::PMU_EVENT), noted);
            // No message was out of order or refused.
            let messages = card.note_values(note::PMU_MESSAGES);
            assert!(messages.iter().all(|count| *count == 0));
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(!session.distrusted());
        });
        assert!(found == undisturbed, "{events:?}");
    }
}

#[test]
fn any_other_event_ends_the_list() {
    // The same one before the equations are started, and other ones after that.
    for (number, kind) in [
        (1, 0x1301),
        (37, 0x1301),
        (38, 0x1300),
        (40, 0x0d01),
        (41, 0x0f01),
        (42, 0x1302),
    ] {
        let mut card = Card::new();
        let sent = sent_with(number);
        card.events = vec![(sent - 1, kind)];
        assert_fails(card, &Board::new(), Error::PmuFirmware, sent);
    }
    // One of the others behind the known one.
    let mut card = Card::new();
    let sent = sent_with(41);
    card.events = vec![(sent - 1, 0x1301), (sent - 1, 0x0a03)];
    assert_fails(card, &Board::new(), Error::PmuFirmware, sent);
}

/// The same in the requests before the list, which every start sends.
#[test]
fn an_event_before_the_list_ends_the_start() {
    for request in 0..EARLIER {
        let mut card = Card::new();
        card.events = vec![(request, 0x1301)];
        with_list(&mut card, &Board::new(), |card, session, _, result| {
            assert_eq!(result, Err(Error::PmuFirmware));
            assert_eq!(card.requests.len(), request + 1);
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [Stage::Requests as u32]);
            assert!(session.distrusted() && !card.pmu_live);
        });
    }
}

/// Runs a good start with the list, then `then` on the card in use.
fn in_use(card: &mut Card, then: impl FnOnce(&mut Card, &mut Session, &mut Transport)) {
    let board = Board::new();
    let mut buffer: Box<[u8; BUFFER_BYTES]> = vec![0xee; BUFFER_BYTES].try_into().unwrap();
    let mut answers = None;
    let list = StartList {
        records: &board,
        buffer: &mut buffer,
        answers: &mut answers,
    };
    let mut session = Session::default();
    let init = |_: &mut Card| Ok(());
    with_transport(
        card,
        &mut session,
        Some(list),
        init,
        |card, session, transport, _, result| {
            assert!(result.is_ok());
            then(card, session, transport);
        },
    );
}

#[test]
fn the_event_of_the_equations_is_taken_while_the_card_is_in_use() {
    let mut card = Card::new();
    in_use(&mut card, |card, session, transport| {
        let noted = card.note_values(note::PMU_EVENT).len();
        // One pass with nothing there, then more than the queue holds, a full queue at a time.
        for waiting in [0, 1, 15, 15, 0, 14, 2] {
            for _ in 0..waiting {
                card.post_event(0x1301);
            }
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(take_messages(card, session, transport), Ok(()));
            assert_eq!(card.read32(MSGQ_TAIL), card.read32(MSGQ_HEAD));
        }
        // It would fill the notes.
        assert_eq!(card.note_values(note::PMU_EVENT).len(), noted);
        assert!(session.pmu_runs() && !session.distrusted() && card.pmu_live);
    });
}

#[test]
fn any_other_event_stops_the_pmu_while_the_card_is_in_use() {
    for kind in [0x0a03, 0x1300, 0x1302] {
        let mut card = Card::new();
        in_use(&mut card, |card, session, transport| {
            card.post_event(0x1301);
            card.post_event(kind);
            assert_eq!(
                take_messages(card, session, transport),
                Err(Error::PmuFirmware)
            );
            assert_eq!(card.note_values(note::PMU_EVENT).last(), Some(&kind));
            assert!(session.distrusted() && !session.voltage_changed());
            assert!(!session.pmu_runs() && !card.pmu_live);
            // The queue is left alone from then on.
            card.post_event(0x1301);
            assert_eq!(take_messages(card, session, transport), Ok(()));
            assert_ne!(card.read32(MSGQ_TAIL), card.read32(MSGQ_HEAD));
        });
    }
}

/// It says nothing about the card, so that one can be started again.
#[test]
fn a_board_without_records_is_refused_before_the_card_is_touched() {
    let mut board = Board::new();
    board.lacks = Some((0x14, 0x23));
    let mut card = Card::new();
    let (answers, _) = with_list(&mut card, &board, |card, session, _, result| {
        assert_eq!(result, Err(Error::Firmware));
        let failed = card.note_values(note::FAILED_STAGE);
        assert_eq!(failed, [Stage::Check as u32]);
        assert!(card.requests.is_empty());
        card.assert_left_alone();
        assert!(!session.distrusted() && !session.needs_stop());
        assert!(!session.still_protected());
    });
    assert_eq!(answers, None);
    board.lacks = None;
    with_list(&mut card, &board, |_, _, _, result| assert!(result.is_ok()));
}

#[test]
fn the_voltage_is_compared_while_a_group_is_written() {
    // The second piece of the largest group.
    let group = groups().max_by_key(|group| group.bytes).unwrap();
    let surface = Layout::new(VRAM, &[]).unwrap().surface();
    let start = surface + u64::from(group.offset);
    let mut card = Card::with(Wrong::VoltageAtStore(start + PIECE as u64));
    let board = Board::new();
    with_list(&mut card, &board, |card, session, _, result| {
        assert_eq!(result, Err(Error::Voltage));
        assert_eq!(card.requests.len(), sent_with(3));
        assert!(session.voltage_changed() && !card.pmu_live);
        let third = start + 2 * PIECE as u64;
        assert!(!card.holds(third, &content(group)[2 * PIECE..][..PIECE]));
    });
}
