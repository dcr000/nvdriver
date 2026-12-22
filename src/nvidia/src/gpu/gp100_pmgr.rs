//! GP100 board power through NVIDIA's PMU firmware (module parameter `gp100_pmgr`, report 37):
//! the PMGR part of the stock sequence on top of the clock plan.
//!
//! Stock sends the five PMGR SETs (#5..#9, `gp100_replay::PLAN`, classes 0x2a, 0x26, 0x27,
//! 0x28, 0x29) after the PERF SETs, PMGR_LOAD (#137) once its first clock point is set, a GET
//! of class 0x28 for every power reading (#153), and the PMGR unload (#168) after its last
//! point. The members come from the card's private image only; nothing recorded is here.
//! [`Pmgr`] keeps that order and stops at the first answer that is not status 0.

use super::gp100_replay::{Request, Source, HEADER_BYTES, MAX_REQUEST};

/// The parameter: 0 off; bit 0 the SETs, PMGR_LOAD and the reading; the other bits are
/// one experiment each (report 37 addendum), only with bit 0.
pub const PARAM_ON: u32 = 1;
/// Bit 1: THERM function 2 with body 1 right after PMGR_LOAD (stock #138, 1.4..2.0 ms after
/// #137 in every recorded start), and with body 0 before the PMGR unload (stock #167).
pub const PARAM_THERM: u32 = 2;
/// Bits 2..4, the SET bisect (report 37 addendum B): leave out SET #9 (class 0x29, the power
/// policies), also #8 (0x28, the monitor and channels; no reading then), also #7 (0x27, the
/// power devices). Each later class refers to the earlier ones (policies to channels, channels
/// to devices), so a class is only left out together with every later one: 5, 13 and 29. The
/// classes left out move the sequence on as if answered 0, nothing sent; PMGR_LOAD follows the
/// SETs that were sent (nvgpu's `pmgr_send_pmgr_tables_to_pmu` skips an empty device, monitor
/// or policy group and still sends its PMGR load).
pub const PARAM_NO_POLICIES: u32 = 4;
pub const PARAM_NO_MONITOR: u32 = 8;
pub const PARAM_NO_DEVICES: u32 = 16;
/// Every bit the parameter knows.
pub const PARAM_KNOWN: u32 =
    PARAM_ON | PARAM_THERM | PARAM_NO_POLICIES | PARAM_NO_MONITOR | PARAM_NO_DEVICES;

/// What the parameter asks for: None when off, or for a value with an unknown bit, without
/// bit 0, or leaving out a class but not every later one (refused).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Options {
    /// THERM function 2 around PMGR (`PARAM_THERM`).
    pub therm: bool,
    /// The SETs left out: bit `stock - FIRST_SET` (bits 2..4 for #7..#9).
    pub leave: u8,
}

impl Options {
    /// Whether SET `stock` goes out (every other request: true).
    pub fn sends(self, stock: u8) -> bool {
        !(FIRST_SET..=LAST_SET).contains(&stock) || self.leave & 1 << (stock - FIRST_SET) == 0
    }

    /// Whether the status GET can be sent: its region header is SET #8's, so only with #8 sent.
    pub fn reads(self) -> bool {
        self.sends(STATUS_SET)
    }
}

pub fn options(parameter: u32) -> Result<Option<Options>, u32> {
    if parameter == 0 {
        return Ok(None);
    }
    if parameter & PARAM_ON == 0 || parameter & !PARAM_KNOWN != 0 {
        return Err(parameter);
    }
    let monitor = parameter & PARAM_NO_MONITOR != 0;
    let policies = parameter & PARAM_NO_POLICIES != 0;
    if parameter & PARAM_NO_DEVICES != 0 && !monitor || monitor && !policies {
        return Err(parameter);
    }
    let mut leave = 0;
    for (bit, stock) in [
        (PARAM_NO_DEVICES, 7),
        (PARAM_NO_MONITOR, 8),
        (PARAM_NO_POLICIES, 9),
    ] {
        if parameter & bit != 0 {
            leave |= 1 << (stock - FIRST_SET);
        }
    }
    Ok(Some(Options {
        therm: parameter & PARAM_THERM != 0,
        leave,
    }))
}

/// After PMGR_LOAD answered, before the climb goes on: milliseconds at rung 0 with nothing sent
/// and the guard checked (the halt of the first run came 20..21 ms after PMGR_LOAD; a halt here
/// finds the card at its lowest point, not under the next move).
pub const LOAD_SETTLE_MS: u32 = 250;

/// Stock indices of the PMGR SETs, in stock order (the plan's #5..#9).
pub const FIRST_SET: u8 = 5;
pub const LAST_SET: u8 = 9;
/// The SET whose group header the status GET's region holds (class 0x28).
pub const STATUS_SET: u8 = 8;

/// PMGR_LOAD: unit 0x18 function 2, 4 zero body bytes.
pub const LOAD: Request = built(137, 0x02, 0x14, 0, Source::Built, &[]);
/// The power monitor status GET (class 0x28): its region holds the header of SET #8.
pub const STATUS: Request = built(
    153,
    0x00,
    0x14,
    96,
    Source::Get {
        set: STATUS_SET,
        offset: 0x3_8690,
        size: 0xe20,
    },
    &[(0x10, 0x28), (0x11, 1)],
);
/// The PMGR unload: unit 0x18 function 3, no body.
pub const UNLOAD: Request = built(168, 0x03, 0x10, 0, Source::Built, &[]);
/// THERM function 2, body 1 (stock #138) and body 0 (stock #167): 20 bytes, the body word at
/// +0x10.
pub const THERM_ON: Request = Request {
    unit: 0x14,
    pmgr: false,
    ..built(138, 0x02, 0x14, 0, Source::Built, &[(0x10, 1)])
};
pub const THERM_OFF: Request = Request {
    unit: 0x14,
    pmgr: false,
    ..built(167, 0x02, 0x14, 0, Source::Built, &[])
};

/// The GET region: the object mask at +8, channel k's status at +0x10 + 0x60 k: type byte at
/// +0, power (mW) at +0x0c.
pub const STATUS_MASK_AT: u32 = 8;
pub const CHANNEL_AT: u32 = 0x10;
pub const CHANNEL_POWER_AT: u32 = 0x0c;
/// The bytes of an E32 group header the GET copies from SET #8 (type, 0xff, class, count, mask).
pub const STATUS_HEAD_BYTES: usize = 12;

/// The sanity window of a reading (mW); outside it power.draw is N/A.
pub const MAX_BOARD_MW: u32 = 300_000;

const fn built(
    stock: u8,
    function: u8,
    bytes: u16,
    scratch: u16,
    source: Source,
    pokes: &'static [(u8, u8)],
) -> Request {
    Request {
        stock,
        step: 3,
        pmgr: true,
        unit: 0x18,
        function,
        bytes,
        scratch,
        source,
        pokes,
        extra: 0,
        flags: 0,
        high: false,
        expect: 0,
    }
}

/// The request bytes of `LOAD`, `STATUS` or `UNLOAD` (nothing from the image: no body).
pub fn build<'o>(request: &Request, out: &'o mut [u8; MAX_REQUEST]) -> &'o mut [u8] {
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(0);
    }
    out[0] = request.flags;
    out[1] = request.unit;
    out[2] = request.function;
    for &(offset, value) in request.pokes {
        out[usize::from(offset)] = value;
    }
    let bytes = usize::from(request.bytes).clamp(HEADER_BYTES, MAX_REQUEST);
    &mut out[..bytes]
}

/// Channel 0 (the board total) of a status GET: the mask word, the channel's first word (type in
/// the low byte) and its power. None when the firmware did not fill channel 0 or the value is
/// outside 0..=`MAX_BOARD_MW`.
pub fn board_mw(mask: u32, first: u32, power_mw: u32) -> Option<u32> {
    (mask & 1 != 0 && first & 0xff != 0 && power_mw <= MAX_BOARD_MW).then_some(power_mw)
}

/// `note::PMGR` status of a request whose transport stopped while it was out.
pub const STATUS_TRANSPORT_STOPPED: u32 = 0x2_0000;

/// What the bring-up's early status GET (the first reading, kernel `pmgr_first_read`) does with
/// its answer. Unlike the tick's GET, only status 0 moves the sequence (`Pmgr::answered`); any
/// other answer leaves it as it was, so the tick tries again as before.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FirstRead {
    /// Status 0: as the tick's GET, then the reading.
    Answered,
    /// The transport stopped: no reading, nothing noted, state untouched.
    TransportStopped,
    /// Any other status: no reading, one note, state untouched.
    Refused,
}

pub fn first_read(status: u32) -> FirstRead {
    match status {
        0 => FirstRead::Answered,
        STATUS_TRANSPORT_STOPPED => FirstRead::TransportStopped,
        _ => FirstRead::Refused,
    }
}

/// Where the PMGR sequence is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pmgr {
    /// Not asked for, or unloaded.
    Off,
    /// The SETs: the stock index of the next one.
    Setting(u8),
    /// The first SET is in the firmware's queue, not answered yet.
    First,
    /// Every SET answered 0: PMGR_LOAD next.
    Set,
    /// PMGR_LOAD answered 0: readings, then the unload.
    Loaded,
    /// An answer that was not status 0: nothing more.
    Stopped,
}

impl Pmgr {
    pub fn start(on: bool) -> Self {
        if on {
            Self::Setting(FIRST_SET)
        } else {
            Self::Off
        }
    }

    /// Whether the request with stock index `stock` goes out now.
    pub fn wants(self, stock: u8) -> bool {
        match self {
            Self::Setting(next) => stock == next,
            Self::First => stock == FIRST_SET,
            Self::Set => stock == LOAD.stock,
            Self::Loaded => stock == STATUS.stock || stock == UNLOAD.stock,
            Self::Off | Self::Stopped => false,
        }
    }

    /// After a PMGR request reached the firmware's queue, before its answer is looked at: a halt
    /// or trip seen from here on counts as one after a request (`sent`), also when it is the
    /// first one and its answer never comes.
    pub fn posted(self) -> Self {
        match self {
            Self::Setting(FIRST_SET) => Self::First,
            other => other,
        }
    }

    /// After request `stock` (which `wants` allowed) was answered with `status` (0 OK; a refusal,
    /// a timeout or no answer is anything else).
    pub fn answered(self, stock: u8, status: u32) -> Self {
        if !self.wants(stock) || status != 0 {
            return Self::Stopped;
        }
        match self {
            Self::Setting(LAST_SET) => Self::Set,
            Self::Setting(next) => Self::Setting(next + 1),
            Self::First => Self::Setting(FIRST_SET + 1),
            Self::Set => Self::Loaded,
            Self::Loaded if stock == UNLOAD.stock => Self::Off,
            other => other,
        }
    }

    pub fn loaded(self) -> bool {
        self == Self::Loaded
    }

    /// Whether any PMGR request went out (a SET at least), so a PMU halt or guard trip from
    /// here on drops PMGR for the module's life.
    pub fn sent(self) -> bool {
        match self {
            Self::Setting(next) => next > FIRST_SET,
            Self::First | Self::Set | Self::Loaded => true,
            Self::Off | Self::Stopped => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::gp100_replay::PLAN;
    use super::*;

    #[test]
    fn sets_are_the_plans_pmgr_requests_in_stock_order() {
        let sets: [(u8, u8); 5] = [(5, 0x2a), (6, 0x26), (7, 0x27), (8, 0x28), (9, 0x29)];
        let found = PLAN.iter().filter(|request| request.pmgr);
        let mut count = 0;
        for (request, (stock, class)) in found.zip(sets) {
            assert_eq!((request.stock, request.unit), (stock, 0x18));
            assert_eq!(request.source, Source::Set);
            assert_eq!(request.pokes, &[(0x10, class)]);
            count += 1;
        }
        assert_eq!(count, 5);
        // The GET's region header comes from SET #8 (class 0x28).
        assert!(matches!(STATUS.source, Source::Get { set: 8, .. }));
        assert_eq!(STATUS.pokes[0], (0x10, 0x28));
        // LOAD after every plan request (stock's place: after its first point).
        assert!(PLAN.iter().all(|request| request.stock < LOAD.stock));
        const { assert!(LOAD.stock < STATUS.stock && STATUS.stock < UNLOAD.stock) };
    }

    #[test]
    fn order_is_the_five_sets_then_load_then_readings_and_unload() {
        let mut pmgr = Pmgr::start(true);
        assert!(!pmgr.wants(LOAD.stock) && !pmgr.wants(STATUS.stock));
        for stock in FIRST_SET..=LAST_SET {
            for state in [pmgr, pmgr.posted()] {
                for other in [FIRST_SET, 7, LAST_SET, LOAD.stock] {
                    assert_eq!(state.wants(other), other == stock);
                }
            }
            assert_eq!(pmgr.posted().answered(stock, 0), pmgr.answered(stock, 0));
            pmgr = pmgr.posted().answered(stock, 0);
        }
        assert_eq!(pmgr, Pmgr::Set);
        assert!(pmgr.wants(LOAD.stock) && !pmgr.wants(STATUS.stock));
        pmgr = pmgr.answered(LOAD.stock, 0);
        assert!(pmgr.loaded());
        for _ in 0..3 {
            pmgr = pmgr.answered(STATUS.stock, 0);
            assert!(pmgr.loaded());
        }
        assert!(!pmgr.wants(LOAD.stock) && !pmgr.wants(FIRST_SET));
        pmgr = pmgr.answered(UNLOAD.stock, 0);
        assert_eq!(pmgr, Pmgr::Off);
        assert!(!pmgr.wants(STATUS.stock) && !pmgr.wants(UNLOAD.stock));
        let off = Pmgr::start(false);
        assert!((0..=u8::MAX).all(|stock| !off.wants(stock)));
    }

    #[test]
    fn any_answer_but_0_stops_for_good() {
        // A refusal (status 1), a timeout and a transport refusal (0x1_0000 | status).
        for status in [1, 0x65, 0x1_0003] {
            let states = [
                Pmgr::Setting(FIRST_SET),
                Pmgr::First,
                Pmgr::Setting(8),
                Pmgr::Set,
                Pmgr::Loaded,
            ];
            for state in states {
                let stock = match state {
                    Pmgr::Setting(next) => next,
                    Pmgr::First => FIRST_SET,
                    Pmgr::Set => LOAD.stock,
                    _ => STATUS.stock,
                };
                let stopped = state.answered(stock, status);
                assert_eq!(stopped, Pmgr::Stopped);
                assert!((0..=u8::MAX).all(|stock| !stopped.wants(stock)));
                assert_eq!(stopped.answered(stock, 0), Pmgr::Stopped);
            }
        }
        // A request out of order is never taken as answered.
        assert_eq!(Pmgr::Setting(6).answered(7, 0), Pmgr::Stopped);
        let early = Pmgr::Setting(LAST_SET).answered(STATUS.stock, 0);
        assert_eq!(early, Pmgr::Stopped);
    }

    #[test]
    fn parameter_bits() {
        assert_eq!(options(0), Ok(None));
        let plain = Options::default();
        assert_eq!(options(1), Ok(Some(plain)));
        assert_eq!(
            options(3),
            Ok(Some(Options {
                therm: true,
                ..plain
            }))
        );
        // An experiment bit without bit 0, or a bit nobody knows: refused.
        for refused in [2, 4, 0x8000_0001, 0x21] {
            assert_eq!(options(refused), Err(refused));
        }
        // A class left out without every later one: refused.
        for refused in [9, 17, 21, 25, 11] {
            assert_eq!(options(refused), Err(refused));
        }
    }

    #[test]
    fn the_bisect_leaves_out_the_last_classes() {
        let sent = |parameter| {
            let options = options(parameter).unwrap().unwrap();
            let sets = (FIRST_SET..=LAST_SET).filter(|&stock| options.sends(stock));
            let mut out = [0u8; 5];
            let count = sets
                .zip(out.iter_mut())
                .map(|(stock, slot)| *slot = stock)
                .count();
            (out, count, options.reads())
        };
        assert_eq!(sent(1), ([5, 6, 7, 8, 9], 5, true));
        assert_eq!(sent(5), ([5, 6, 7, 8, 0], 4, true));
        assert_eq!(sent(7), ([5, 6, 7, 8, 0], 4, true));
        assert_eq!(sent(13), ([5, 6, 7, 0, 0], 3, false));
        assert_eq!(sent(29), ([5, 6, 0, 0, 0], 2, false));
        assert_eq!(sent(31), ([5, 6, 0, 0, 0], 2, false));
        // The requests outside the SETs are never left out.
        let least = options(29).unwrap().unwrap();
        for stock in [
            LOAD.stock,
            STATUS.stock,
            UNLOAD.stock,
            THERM_ON.stock,
            4,
            10,
        ] {
            assert!(least.sends(stock));
        }
        // The first SET always goes out, so a halt after a bisect start still drops PMGR.
        assert!(least.sends(FIRST_SET) && Pmgr::start(true).answered(FIRST_SET, 0).sent());
    }

    #[test]
    fn a_halt_drops_pmgr_once_a_request_went_out() {
        assert!(!Pmgr::start(true).sent());
        assert!(!Pmgr::Off.sent() && !Pmgr::Stopped.sent());
        // The first SET is out and its answer has not come: from its posting on, not from its
        // answer on.
        assert!(Pmgr::start(true).posted().sent());
        // Posting changes nothing else, and nothing when PMGR is off or stopped.
        let states = [Pmgr::Off, Pmgr::Setting(6), Pmgr::Set, Pmgr::Loaded];
        for state in states.into_iter().chain([Pmgr::Stopped]) {
            assert_eq!(state.posted(), state);
        }
        assert!(Pmgr::Setting(FIRST_SET + 1).sent());
        assert!(Pmgr::Set.sent() && Pmgr::Loaded.sent());
    }

    #[test]
    fn therm_requests_are_built_as_recorded() {
        let mut out = [0u8; MAX_REQUEST];
        let on = build(&THERM_ON, &mut out);
        assert_eq!(on.len(), 0x14);
        assert_eq!(&on[..4], &[0x00, 0x14, 0x02, 0x00]);
        assert_eq!(&on[0x10..], &[1, 0, 0, 0]);
        let off = build(&THERM_OFF, &mut out);
        assert_eq!(&off[..4], &[0x00, 0x14, 0x02, 0x00]);
        assert!(off[4..].iter().all(|&byte| byte == 0));
        // Never part of the PMGR state machine.
        let loaded = Pmgr::Loaded;
        assert!(!loaded.wants(THERM_ON.stock) && !loaded.wants(THERM_OFF.stock));
    }

    #[test]
    fn requests_are_built_as_recorded() {
        let mut out = [0xa5u8; MAX_REQUEST];
        let load = build(&LOAD, &mut out);
        assert_eq!(load.len(), 0x14);
        assert_eq!(&load[..4], &[0x00, 0x18, 0x02, 0x00]);
        assert!(load[4..].iter().all(|&byte| byte == 0));
        let unload = build(&UNLOAD, &mut out);
        assert_eq!(unload.len(), 0x10);
        assert_eq!(&unload[..4], &[0x00, 0x18, 0x03, 0x00]);
        let status = build(&STATUS, &mut out);
        assert_eq!(status.len(), 0x14);
        assert_eq!(&status[..3], &[0x00, 0x18, 0x00]);
        assert_eq!(&status[0x10..], &[0x28, 0x01, 0x00, 0x00]);
        assert_eq!(STATUS.scratch, 96);
    }

    #[test]
    fn first_read_moves_on_only_at_status_0() {
        assert_eq!(first_read(0), FirstRead::Answered);
        let stopped = first_read(STATUS_TRANSPORT_STOPPED);
        assert_eq!(stopped, FirstRead::TransportStopped);
        let refused = [1, 0x1f, 0x1_0000, 0x1_0003, 0x2_0001, 0x3_0005, 0x4_0000];
        for status in refused.into_iter().chain([u32::MAX]) {
            assert_eq!(first_read(status), FirstRead::Refused, "{status:#x}");
        }
    }

    #[test]
    fn reading_decodes_channel_0_in_the_window() {
        // As read at stock's GET: mask 0xcff, type 1, 140148 mW (nvidia-smi: 140.15 W).
        assert_eq!(board_mw(0xcff, 1, 140_148), Some(140_148));
        assert_eq!(board_mw(0xcff, 0x0100_0001, 0), Some(0));
        assert_eq!(board_mw(1, 1, MAX_BOARD_MW), Some(MAX_BOARD_MW));
        assert_eq!(board_mw(0xcff, 1, MAX_BOARD_MW + 1), None);
        assert_eq!(board_mw(0xcff, 1, u32::MAX), None);
        // Channel 0 not in the mask, or its status not filled (the region is zeroed first).
        assert_eq!(board_mw(0xcfe, 1, 140_148), None);
        assert_eq!(board_mw(0xcff, 0x100, 140_148), None);
        assert_eq!(board_mw(0, 0, 0), None);
    }
}
