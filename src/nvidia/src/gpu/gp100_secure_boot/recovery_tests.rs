// SPDX-License-Identifier: MIT
extern crate std;
use super::{
    super::{
        card::{
            with_transport, Card, Wrong, FB_MMU_WRITE, FECS, GPCCS, GRAPHICS, PMC, PMC_BITS, PMU,
        },
        check_in_use,
        memory::AcrImage,
        stop, stop_late, PMC_ENABLE,
    },
    *,
};
use crate::gpu::{
    gr_golden::FECS_METHOD_PUSH,
    legacy_hal::pre_gsp_boot::{FALCON_DMACTL_SCRUBBING, NV_PMC_ENABLE_PMU_BIT},
    pmu_fbq::{tests::message_element, ELEMENTS},
    pmu_ls_start::DMACTL,
};
use std::vec::Vec;

/// What a second and any later start of the falcons asks of the PMU.
const TWO_REQUESTS: [(u8, u8, u32, u8); 2] = [(10, 2, 2, 1), (10, 2, 3, 1)];
const FIRST_REQUESTS: usize = 3;
/// A voltage register, and an answer that is none.
const VOLTAGE_LINE: u32 = 0xd628;
const NO_ANSWER: u32 = 0xbadf_1100;

/// The last write of PGRAPH's real setup. Its write of `PGRAPH_FIFO_ACCESS` does not outlive the
/// start of FECS and is left out, so that only the recovery itself can let PFIFO in.
const SETUP: (u32, u32) = (0x40_0134, u32::MAX);
const LET_IN: (u32, u32) = (PGRAPH_FIFO_ACCESS, 0x1_0001);
const HALT: (u32, u32) = (FECS_METHOD_PUSH, 4);

/// A good start, after which the golden context lets PFIFO in, then `then` with a recovery.
fn with_recovery(
    card: &mut Card,
    then: impl FnOnce(
        &mut Card,
        &mut Session,
        AcrImage<'_>,
        &mut dyn FnMut(&mut Card, &mut Session) -> Result<(), Error>,
    ),
) {
    let init = |card: &mut Card| Ok(card.write32(SETUP.0, SETUP.1)?);
    let mut session = Session::default();
    with_transport(
        card,
        &mut session,
        init,
        |card, session, transport, unload, result| {
            let sizes = result.unwrap();
            assert_eq!(card.get(PGRAPH_FIFO_ACCESS), 0);
            card.set(LET_IN.0, LET_IN.1);
            card.writes.clear();
            card.notes.clear();
            assert_eq!(card.steps, []);
            then(card, session, unload, &mut |card, session| {
                recover(card, session, transport, sizes, init)
            });
        },
    );
}

#[test]
fn a_recovery_resets_graphics_alone_and_loads_both_falcons_again() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, unload, recover| {
        // Often enough for both queues to wrap.
        for round in 0..10 {
            card.writes.clear();
            card.notes.clear();
            card.steps.clear();
            // One read without an answer is none at all.
            card.bad_reads = Some((VOLTAGE_LINE, NO_ANSWER, 1));
            assert_eq!(recover(card, session), Ok(()), "{round}");
            let letters: Vec<u8> = card.steps.iter().map(|step| step.0 as u8).collect();
            assert_eq!(letters, b"defghi");
            assert!(card.steps.iter().all(|step| step.1 == 0));
            let sent = card.requests.len() as u32;
            assert_eq!(sent, 5 + 2 * round);
            assert_eq!(card.requests[sent as usize - 2..], TWO_REQUESTS);
            let order = [
                (PGRAPH_FIFO_ACCESS, 0x1_0000),
                (FECS_MAILBOX1, u32::MAX),
                HALT,
                (PMC_ENABLE, PMC_BITS & !GRAPHICS),
                (PMC_ENABLE, PMC_BITS),
                SETUP,
                (0x10_a4a4, (sent - 1) % ELEMENTS),
                (0x10_a4a4, sent % ELEMENTS),
                (GPCCS + 0x130, 2),
                (FECS + 0x130, 2),
                (FECS_METHOD_PUSH, 0x21),
                (FECS_METHOD_PUSH, 0x10),
                LET_IN,
            ]
            .map(|write| card.position(write));
            assert!(order.is_sorted(), "{order:?}");
            assert_eq!(card.get(LET_IN.0), LET_IN.1);
            // PFIFO and the copy engine stay on. The PMU is not started, bound or reset again, and
            // neither the region nor the MMU's buffers change.
            assert_eq!(card.writes_to(PMC_ENABLE..PMC_ENABLE + 4), 2);
            for register in [PMU + 0x100, PMU + 0x104, PMU + 0x130, PMU + 0x480] {
                assert_eq!(card.writes_to(register..register + 4), 0);
            }
            assert_eq!(card.writes_to(0x10_0c00..0x10_1000), 0);
            assert_eq!(card.writes_to(0x1f_ac00..0x1f_b000), 0);
            assert!(card.pmu_live && card.protected());
            assert!(!session.distrusted() && !session.unreadable());
            let ended = (round * 2 + 4) % ELEMENTS;
            let queue = card.note_values(note::RECOVERY_QUEUE);
            assert_eq!(queue, [ended << 16 | ended]);
            assert_eq!(card.note_values(note::STAGE), [2, 8, 13, 10]);
            assert_eq!(card.note_values(note::LOAD_STAGE), [12, 13]);
            assert_eq!(card.note_values(note::BOOTSTRAP_REQUEST), [0, 0]);
            assert_eq!(card.note_values(note::REPLY_COPY), [2, 2]);
            assert_eq!(card.note_values(note::PMU_EVENTS_DROPPED), [0]);
            assert_eq!(card.note_values(note::FAILED_STAGE), []);
            assert_eq!(card.note_values(note::RECOVERY_HALT), [1]);
            assert_eq!(card.note_values(note::RECOVERY_RESULT), [0]);
            assert_eq!(card.note_values(note::RECOVERY_MS).len(), 1);
        }
        assert_eq!(check_in_use(card, session), Ok(()));
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
        assert!(!session.distrusted());
    });
}

/// A recovery that `change` lets fail in `step`.
fn check_failure(
    change: impl FnOnce(&mut Card),
    error: Error,
    failed_step: RecoveryStep,
    requests: usize,
) {
    let stage = match failed_step {
        RecoveryStep::FifoOut | RecoveryStep::Reset => Stage::Reset,
        RecoveryStep::Loaded => Stage::Requests,
        _ => Stage::Falcons,
    };
    let name = (failed_step, error);
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, unload, recover| {
        change(card);
        let sent = FIRST_REQUESTS + requests;
        assert_eq!(recover(card, session), Err(error), "{name:?}");
        assert_eq!(card.requests.len(), sent, "{name:?}");
        let failed = card.note_values(note::FAILED_STAGE);
        assert_eq!(failed, [stage as u32], "{name:?}");
        let errno = error.errno();
        let given_up = if card.graphics_stays_on { errno } else { 0 };
        let steps = [(failed_step, errno), (RecoveryStep::GivenUp, given_up)];
        assert_eq!(card.steps[card.steps.len() - 2..], steps);
        let noted = card.note_values(note::RECOVERY_RESULT);
        assert_eq!(noted, [errno as u32]);
        // The PMU is stopped, nothing is loaded in graphics, and the copy engine still runs.
        assert!(!card.pmu_live && card.protected(), "{name:?}");
        assert!(card.graphics_stays_on || card.loaded == [false; 2]);
        assert_eq!(card.get(PMC_ENABLE), PMC_BITS, "{name:?}");
        let kept = PMC_BITS & !GRAPHICS & !NV_PMC_ENABLE_PMU_BIT;
        let mut enables = card.writes.iter().filter(|write| write.0 == PMC_ENABLE);
        assert!(enables.all(|write| write.1 & kept == kept));
        // Only a changed voltage concerns the other cards.
        let changed = error == Error::Voltage;
        let unreadable = error == Error::Unreadable;
        assert_eq!(session.voltage_changed(), changed, "{name:?}");
        assert_eq!(session.unreadable(), unreadable, "{name:?}");
        assert_eq!(session.distrusted(), !unreadable, "{name:?}");
        // No second try: no request, no falcon started.
        card.writes.clear();
        assert_eq!(recover(card, session), Err(Error::PmuFirmware));
        assert_eq!(card.requests.len(), sent, "{name:?}");
        assert_eq!(card.writes_to(FECS..GPCCS + 0x1000), 0, "{name:?}");
        assert_eq!(session.distrusted(), !unreadable, "{name:?}");
        // The release works as ever.
        card.graphics_stays_on = false;
        card.notes.clear();
        let stopped = stop(card, session, Some(unload));
        let expected = if changed { Err(error) } else { Ok(()) };
        assert_eq!(stopped, expected, "{name:?}");
        let failures = u32::from(changed) << 6;
        assert_eq!(card.note_values(note::STOP_FAILURES), [failures]);
        card.assert_restored();
        assert!(!session.still_protected());
    });
}

#[test]
fn a_failed_recovery_gives_the_card_up_and_the_region_back() {
    let stays_on = |card: &mut Card| card.graphics_stays_on = true;
    check_failure(stays_on, Error::Fault, RecoveryStep::Reset, 0);
    let changes = |card: &mut Card| card.change_voltage();
    check_failure(changes, Error::Voltage, RecoveryStep::FifoOut, 0);
    // A voltage that cannot be read twice in a row concerns this card, it is no change.
    let silent = |card: &mut Card| card.bad_reads = Some((VOLTAGE_LINE, NO_ANSWER, 2));
    check_failure(silent, Error::Unreadable, RecoveryStep::FifoOut, 0);
    for (wrong, error, requests) in [
        (Wrong::NoReply(3), Error::Timeout, 1),
        (Wrong::Refuses(3), Error::PmuFirmware, 1),
        (Wrong::Event(3, (0x0a, 3)), Error::PmuFirmware, 1),
        (Wrong::Halts(3), Error::PmuFirmware, 1),
        (Wrong::VoltageAt(3), Error::Voltage, 1),
        (Wrong::NoReply(4), Error::Timeout, 2),
        (Wrong::Refuses(4), Error::PmuFirmware, 2),
        (Wrong::VoltageAt(4), Error::Voltage, 2),
    ] {
        let goes_wrong = |card: &mut Card| card.wrong = wrong;
        check_failure(goes_wrong, error, RecoveryStep::Loaded, requests);
    }
    let no_fecs = |card: &mut Card| card.fecs_answers = false;
    check_failure(no_fecs, Error::Timeout, RecoveryStep::Started, 2);
    // One of the two bits does not stay.
    for value in [1, 0x1_0000] {
        let kept_out = |card: &mut Card| card.bad_after = Some((LET_IN, (LET_IN.0, value, 1)));
        check_failure(kept_out, Error::Fault, RecoveryStep::Started, 2);
    }
    let with_fecs = |card: &mut Card| card.wrong = Wrong::VoltageWithFecs;
    check_failure(with_fecs, Error::Voltage, RecoveryStep::Voltage, 2);
}

/// The one event that a recovery drops.
const KNOWN: (u8, u8) = (0x13, 1);

/// The PMU sends an event that nobody asked for. A good one has the size 0x18 and the length 0x14.
fn send_event(card: &mut Card, (unit, kind): (u8, u8), size: u8, length: u16) {
    card.post(|number| message_element(unit, size, length, unit, kind, 0, 0, number, 0));
}

#[test]
fn a_recovery_drops_the_known_events_that_wait() {
    // The queue has room for 15. The PMU keeps the 16th and its answer until there is room.
    for events in [1u32, 2, 14, 15, 16] {
        let mut card = Card::new();
        with_recovery(&mut card, |card, session, unload, recover| {
            for _ in 0..events {
                send_event(card, KNOWN, 0x18, 0x14);
            }
            assert_eq!(recover(card, session), Ok(()), "{events}");
            // The start has left both at 4.
            let head = (4 + events.min(15)) % ELEMENTS;
            let queue = card.note_values(note::RECOVERY_QUEUE);
            assert_eq!(queue, [head << 16 | 4], "{events}");
            assert_eq!(card.requests[FIRST_REQUESTS..], TWO_REQUESTS);
            assert_eq!(card.note_values(note::BOOTSTRAP_REQUEST), [0, 0]);
            assert_eq!(card.note_values(note::PMU_EVENTS_DROPPED), [events]);
            assert_eq!(card.note_values(note::PMU_EVENT), []);
            assert_eq!(card.note_values(note::PMU_MESSAGES), [0, 0]);
            assert!(!session.distrusted());
            // Nothing is left for the next one, which has an event before its second answer.
            card.notes.clear();
            card.wrong = Wrong::Event(6, KNOWN);
            assert_eq!(recover(card, session), Ok(()), "{events}");
            let queue = card.note_values(note::RECOVERY_QUEUE)[0];
            assert_eq!(queue >> 16, queue & 0xffff, "{events}");
            assert_eq!(card.note_values(note::PMU_EVENTS_DROPPED), [1]);
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            card.assert_restored();
        });
    }
}

#[test]
fn any_other_message_still_ends_the_recovery() {
    for (kind, size, length, error) in [
        // The same unit, and what the firmware says when it stops.
        ((0x13, 0), 0x18, 0x14, Error::PmuFirmware),
        ((0x0f, 1), 0x18, 0x14, Error::PmuFirmware),
        // The known event without a length, and with one beyond its size.
        (KNOWN, 0x18, 0, Error::PmuFirmware),
        (KNOWN, 0x18, 0x15, Error::PmuFirmware),
        // These stay in the queue, so the answer behind them is never read: a length beyond the
        // element, and a size that no message has.
        (KNOWN, 0x18, 0x3c, Error::Timeout),
        (KNOWN, 0x34, 0x30, Error::Timeout),
    ] {
        // Alone, and behind one that is dropped.
        for before in [0, 1] {
            let sends = |card: &mut Card| {
                for _ in 0..before {
                    send_event(card, KNOWN, 0x18, 0x14);
                }
                send_event(card, kind, size, length);
            };
            check_failure(sends, error, RecoveryStep::Loaded, 1);
        }
    }
    // One pass takes 32 messages, and the answer is one more.
    let floods = |card: &mut Card| {
        for _ in 0..32 {
            send_event(card, KNOWN, 0x18, 0x14);
        }
    };
    check_failure(floods, Error::PmuFirmware, RecoveryStep::Loaded, 1);
    // A message is missing before it, or it is damaged.
    for (gap, damage) in [(1, 0), (0, 1)] {
        let irregular = |card: &mut Card| {
            card.post(|number| {
                message_element(0x13, 0x18, 0x14, 0x13, 1, 0, 0, number + gap, damage)
            });
        };
        check_failure(irregular, Error::PmuFirmware, RecoveryStep::Loaded, 1);
    }
}

#[test]
fn dropped_events_are_no_answer() {
    for (events, at, requests) in [(1, 3, 1), (15, 3, 1), (15, 4, 2)] {
        let silent = |card: &mut Card| {
            card.wrong = Wrong::NoReply(at);
            for _ in 0..events {
                send_event(card, KNOWN, 0x18, 0x14);
            }
        };
        check_failure(silent, Error::Timeout, RecoveryStep::Loaded, requests);
    }
}

#[test]
fn a_fecs_that_does_not_halt_is_reset_all_the_same() {
    // Done, failed, no answer: then the mailbox still holds what the driver wrote.
    let took = [(1, 1), (2, 2), (0, u32::MAX)].map(|(answer, noted)| {
        let mut card = Card::new();
        with_recovery(&mut card, |card, session, _, recover| {
            card.halt_answer = answer;
            assert_eq!(recover(card, session), Ok(()), "{answer}");
        });
        assert_eq!(card.note_values(note::RECOVERY_HALT), [noted]);
        card.note_values(note::RECOVERY_MS)[0]
    });
    assert_eq!(took[0], took[1]);
    assert!((100..=110).contains(&(took[2] - took[0])), "{took:?}");
    // The voltage is compared in this wait as well.
    let changes = |card: &mut Card| {
        card.halt_answer = 0;
        card.blip = Some((HALT, 60_000_000_000));
    };
    check_failure(changes, Error::Voltage, RecoveryStep::FifoOut, 0);
}

#[test]
fn a_pmu_reset_that_times_out_is_not_a_missing_answer_of_fecs() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, unload, recover| {
        // While FECS halts, a voltage register does not read. The PMU is reset for that, and the
        // scrubbing of its memory does not end.
        card.halt_answer = 0;
        card.bad_after = Some((HALT, (VOLTAGE_LINE, NO_ANSWER, 2)));
        card.set(DMACTL, FALCON_DMACTL_SCRUBBING);
        assert_eq!(recover(card, session), Err(Error::Timeout));
        let errno = Error::Timeout.errno();
        let steps = [RecoveryStep::FifoOut, RecoveryStep::GivenUp].map(|step| (step, errno));
        assert_eq!(card.steps, steps);
        assert_eq!(card.requests.len(), FIRST_REQUESTS);
        assert_eq!(card.note_values(note::RECOVERY_HALT), []);
        assert!(session.distrusted() && session.pmu_runs());
        // `stop` resets the PMU again.
        card.set(DMACTL, 0);
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
        assert!(!session.needs_stop());
    });
}

#[test]
fn graphics_that_does_not_reset_keeps_the_region_until_it_does() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, unload, recover| {
        card.graphics_stays_on = true;
        assert_eq!(recover(card, session), Err(Error::Fault));
        // FECS may still run out of the region: no unload image, and the MMU's buffers stay.
        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Fault));
        assert_eq!(card.note_values(note::STOP_FAILURES), [0b1011]);
        assert_eq!(card.note_values(note::UNLOAD_RESULT), []);
        assert_eq!(card.writes_to(0x10_0c80..0x10_0cd0), 0);
        assert_eq!(card.writes_to(0x1f_ac80..0x1f_acd0), 0);
        assert!(card.protected() && session.still_protected());
        assert!(session.needs_stop() && !session.pmu_runs());
        // The next call does all of it.
        card.graphics_stays_on = false;
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
        assert!(!session.needs_stop() && !session.still_protected());
    });
}

/// A recovery resets GR alone, whether it works or not. The late try after it must not take that for
/// a reset of the card: the MMU's buffers go back, and a changed voltage is found.
#[test]
fn a_late_stop_does_not_take_a_recovery_for_a_reset_of_the_card() {
    for (works, changes) in [(true, false), (false, false), (true, true)] {
        let mut card = Card::new();
        with_recovery(&mut card, |card, session, unload, recover| {
            card.fecs_answers = works;
            assert_eq!(recover(card, session).is_ok(), works);
            // The link is frozen when the session ends.
            card.gone = true;
            assert!(stop(card, session, Some(unload)).is_err());
            assert!(session.needs_stop() && session.still_protected());
            card.gone = false;
            if changes {
                card.change_voltage();
            }
            let late = stop_late(card, session, Some(unload));
            let changed = Err(Error::Voltage);
            assert_eq!(late, if changes { changed } else { Ok(false) });
            assert_eq!(session.voltage_changed(), changes);
            assert!(!session.needs_stop() && !session.still_protected());
            card.assert_restored();
        });
    }
}

/// The other way round: a real reset of the card after a recovery is still noticed. The words from
/// before the start do not go back over those of the reset, and its voltage says nothing.
#[test]
fn a_late_stop_notices_a_reset_of_the_card_after_a_recovery() {
    for (works, released) in [(true, true), (true, false), (false, true), (false, false)] {
        let name = (works, released);
        let mut card = Card::new();
        with_recovery(&mut card, |card, session, unload, recover| {
            card.fecs_answers = works;
            assert_eq!(recover(card, session).is_ok(), works, "{name:?}");
            card.gone = true;
            assert!(stop(card, session, Some(unload)).is_err(), "{name:?}");
            card.gone = false;
            card.reset(released);
            card.writes.clear();
            card.stores.clear();
            let late = stop_late(card, session, Some(unload));
            assert_eq!(late, Ok(released), "{name:?}");
            assert!(!session.voltage_changed(), "{name:?}");
            assert!(!session.needs_stop() && !session.still_protected());
            assert!(!card.protected() && !card.pmu_live, "{name:?}");
            assert_eq!(card.get(FB_MMU_WRITE), 0, "{name:?}");
            if released {
                card.assert_left_alone();
            } else {
                card.assert_rules_kept();
                assert_eq!(card.get(PMC_ENABLE), PMC, "{name:?}");
            }
        });
    }
}

#[test]
fn a_short_change_of_the_voltage_while_fecs_starts_ends_the_recovery() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, _, recover| {
        // It is over before FECS answers.
        card.blip = Some(((FECS + 0x130, 2), 8_000_000));
        card.answers_after = 20_000_000;
        assert_eq!(recover(card, session), Err(Error::Voltage));
        let step = (RecoveryStep::Started, Error::Voltage.errno());
        assert!(card.steps.contains(&step), "{:?}", card.steps);
        assert!(session.voltage_changed() && !card.pmu_live);
    });
}

#[test]
fn a_card_that_goes_with_the_reset_is_not_a_voltage_change() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, _, recover| {
        card.goes_with = Some((PMC_ENABLE, PMC_BITS & !GRAPHICS));
        assert_eq!(recover(card, session), Err(Error::Unreadable));
        assert!(session.unreadable());
        assert!(!session.distrusted() && !session.voltage_changed());
        assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
    });
}

#[test]
fn a_recovery_with_other_units_or_context_sizes_is_no_recovery() {
    // The setup finds other units; the contexts in memory are for the first ones.
    for stage in [Stage::GraphicsInit, Stage::Falcons] {
        let mut card = Card::new();
        let ok = |_: &mut Card| Ok(());
        let mut session = Session::default();
        with_transport(
            &mut card,
            &mut session,
            ok,
            |card, session, transport, unload, result| {
                let mut sizes = result.unwrap();
                let setup = if stage == Stage::Falcons {
                    sizes.main += 0x100;
                    Ok(())
                } else {
                    Err(Error::Fault)
                };
                card.notes.clear();
                let recovered = recover(card, session, transport, sizes, |_| setup);
                assert_eq!(recovered, Err(Error::Fault));
                let failed = card.note_values(note::FAILED_STAGE);
                assert_eq!(failed, [stage as u32]);
                assert!(session.distrusted() && !card.pmu_live && !transport.is_ready());
                assert_eq!(stop(card, session, Some(unload)), Ok(()));
                card.assert_restored();
            },
        );
    }
}

#[test]
fn all_waits_of_a_recovery_share_three_seconds() {
    // Both requests are answered late, then FECS never.
    for (ms, fecs_answers, expected) in [
        (1400, true, Ok(())),
        (1400, false, Err(Error::Timeout)),
        (0, false, Err(Error::Timeout)),
    ] {
        let mut card = Card::new();
        with_recovery(&mut card, |card, session, _, recover| {
            card.wrong = Wrong::Slow(3, ms);
            card.fecs_answers = fecs_answers;
            let start = card.monotonic_ns();
            assert_eq!(recover(card, session), expected);
            let took = (card.monotonic_ns() - start) / 1_000_000;
            assert!((2 * ms..=3100).contains(&took), "{took} ms");
            assert_eq!(card.note_values(note::RECOVERY_MS), [took as u32]);
        });
    }
}

#[test]
fn a_pmu_that_was_stopped_in_use_ends_every_recovery() {
    let mut card = Card::new();
    with_recovery(&mut card, |card, session, unload, recover| {
        card.change_voltage();
        assert_eq!(check_in_use(card, session), Err(Error::Voltage));
        card.writes.clear();
        assert_eq!(recover(card, session), Err(Error::PmuFirmware));
        // Graphics is stopped all the same. No request, no PMU reset.
        let resets = [PMC_BITS & !GRAPHICS, PMC_BITS].map(|value| (PMC_ENABLE, value));
        assert_eq!(card.writes, resets);
        assert_eq!(card.requests.len(), FIRST_REQUESTS);
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
        assert!(!card.protected());
    });
}
