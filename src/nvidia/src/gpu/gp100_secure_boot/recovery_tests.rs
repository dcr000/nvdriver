// SPDX-License-Identifier: MIT
extern crate std;
use super::{
    super::{
        card::{with_transport, Card, Wrong, FECS, GPCCS, GRAPHICS, PMC_BITS, PMU},
        check_in_use,
        memory::AcrImage,
        stop,
    },
    *,
};
use crate::gpu::{
    gr_golden::FECS_METHOD_PUSH, legacy_hal::pre_gsp_boot::NV_PMC_ENABLE_PMU_BIT, pmu_fbq::ELEMENTS,
};
use std::vec::Vec;

/// What a second and any later start of the falcons asks of the PMU.
const TWO_REQUESTS: [(u8, u8, u32, u8); 2] = [(10, 2, 2, 1), (10, 2, 3, 1)];
const FIRST_REQUESTS: usize = 3;
/// A voltage register, and an answer that is none.
const VOLTAGE_LINE: u32 = 0xd628;
const NO_ANSWER: u32 = 0xbadf_1100;

/// A good start, then `then` with a recovery whose graphics setup lets PFIFO in, as the real one
/// does.
fn with_recovery(
    card: &mut Card,
    then: impl FnOnce(
        &mut Card,
        &mut Session,
        AcrImage<'_>,
        &mut dyn FnMut(&mut Card, &mut Session) -> Result<(), Error>,
    ),
) {
    let init = |card: &mut Card| Ok(card.write32(PGRAPH_FIFO_ACCESS, 0x1_0001)?);
    let mut session = Session::default();
    with_transport(
        card,
        &mut session,
        init,
        |card, session, transport, unload, result| {
            let sizes = result.unwrap();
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
                (PMC_ENABLE, PMC_BITS & !GRAPHICS),
                (PMC_ENABLE, PMC_BITS),
                (PGRAPH_FIFO_ACCESS, 0x1_0001),
                (0x10_a4a4, (sent - 1) % ELEMENTS),
                (0x10_a4a4, sent % ELEMENTS),
                (GPCCS + 0x130, 2),
                (FECS + 0x130, 2),
                (FECS_METHOD_PUSH, 0x21),
                (FECS_METHOD_PUSH, 0x10),
            ]
            .map(|write| card.position(write));
            assert!(order.is_sorted(), "{order:?}");
            // PFIFO and the copy engine stay on. The PMU is not started, bound or reset again, and
            // neither the region nor the MMU's buffers change.
            assert_eq!(card.writes_to(PMC_ENABLE..PMC_ENABLE + 4), 2);
            for register in [PMU + 0x100, PMU + 0x104, PMU + 0x130, PMU + 0x480] {
                assert_eq!(card.writes_to(register..register + 4), 0);
            }
            assert_eq!(card.writes_to(0x10_0c00..0x10_1000), 0);
            assert!(card.pmu_live && card.protected());
            assert!(!session.distrusted() && !session.unreadable());
            let ended = (round * 2 + 4) % ELEMENTS;
            let queue = card.note_values(note::RECOVERY_QUEUE);
            assert_eq!(queue, [ended << 16 | ended]);
            assert_eq!(card.note_values(note::STAGE), [2, 8, 13, 10]);
            assert_eq!(card.note_values(note::LOAD_STAGE), [12, 13]);
            assert_eq!(card.note_values(note::BOOTSTRAP_REQUEST), [0, 0]);
            assert_eq!(card.note_values(note::FAILED_STAGE), []);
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
        (Wrong::Event(3), Error::PmuFirmware, 1),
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
    let with_fecs = |card: &mut Card| card.wrong = Wrong::VoltageWithFecs;
    check_failure(with_fecs, Error::Voltage, RecoveryStep::Voltage, 2);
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
