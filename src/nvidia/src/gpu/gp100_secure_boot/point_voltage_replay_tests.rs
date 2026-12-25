// SPDX-License-Identifier: MIT
//! Compares the choice with every point that NVIDIA's driver sent to a card.
//!
//! The points and the answers before them come from files that are made of a recording of the card.
//! They hold its own voltages, so they are not in the repository, and only counts are printed here.
//! A file has one item per line:
//! - `gpc <rail> <first slot> <number>` and `display <MHz> <HUB2CLK MHz> <LOGIC slot> <SRAM slot>`,
//! - `curve`: a new answer, followed by `w <offset> <word>` for its words, both in hex,
//! - `limits <warm> <lowest> <highest>`, for LOGIC and then for SRAM, in microvolts,
//! - `point <1: first of a start> <display kHz> <HUB2CLK kHz> <GPC2CLK kHz>`, then the voltage and
//!   the lowest one for LOGIC and for SRAM,
//! - `skip` for a point without an answer before it, and `#` for a comment.
extern crate std;
use super::*;
use crate::le::idx;
use std::{boxed::Box, collections::BTreeMap, println, vec, vec::Vec};

const HUB2_RAISED_KHZ: u32 = 1_296_000;
/// The lowest GPC2CLK of P0, and P0's nominal display clock. NVIDIA's last point has both.
const LOW_KHZ: u32 = 810_000;
const LOW_DISPLAY_KHZ: u32 = 810_000;

#[derive(Debug, Default, PartialEq, Eq)]
struct Counts {
    points: usize,
    skipped: usize,
    refused: usize,
    /// Rails with both voltages as NVIDIA's.
    equal: usize,
    lower: usize,
    higher: usize,
}

impl Counts {
    fn add(&mut self, ours: Result<[PointVoltage; RAILS], Refused>, sent: &[PointVoltage; RAILS]) {
        self.points += 1;
        let Ok(ours) = ours else {
            self.refused += 1;
            return;
        };
        for (ours, sent) in ours.iter().zip(sent) {
            if ours == sent {
                self.equal += 1;
            } else if ours.target_uv < sent.target_uv || ours.lowest_uv < sent.lowest_uv {
                self.lower += 1;
            } else {
                self.higher += 1;
            }
        }
    }
}

#[derive(Debug, Default)]
struct Replay {
    /// With the display clock of each point.
    same: Counts,
    /// With the display clocks that a driver without a display would use: the one of NVIDIA's last
    /// point at the lowest GPC2CLK, else the highest one. First points of a start are the second.
    planned: [Counts; 2],
    /// By display clock and whether HUB2CLK was raised: how many points, their lowest and highest
    /// GPC2CLK.
    clocks: BTreeMap<(u32, bool), (usize, u32, u32)>,
}

fn replay(text: &str) -> Replay {
    let mut result = Replay::default();
    let mut gpc = [0..0, 0..0];
    let mut display = Vec::new();
    let mut limits = [RailLimits::default(); RAILS];
    let bytes = vec![0; CURVE_BYTES].into_boxed_slice();
    let mut window: Box<[u8; CURVE_BYTES]> = bytes.try_into().unwrap();
    for line in text.lines() {
        let mut words = line.split_whitespace();
        let kind = words.next().unwrap_or("#");
        if kind.starts_with('#') {
            continue;
        }
        let radix = if kind == "w" { 16 } else { 10 };
        let numbers: Vec<u32> = words
            .map(|word| u32::from_str_radix(word, radix).expect(kind))
            .collect();
        match (kind, numbers.as_slice()) {
            ("gpc", &[rail, first, number]) => {
                gpc[rail as usize] = first as usize..(first + number) as usize;
            }
            ("display", &[mhz, _, logic, sram]) => {
                let slots = [logic as usize, sram as usize];
                display.push(DisplayPoint { mhz, slots });
            }
            ("curve", []) => window.fill(0),
            ("w", &[at, word]) => idx::put_u32(&mut *window, at as usize, word),
            ("limits", &[_, _, _, _, _, _]) => {
                for (rail, uv) in limits.iter_mut().zip(numbers.chunks(3)) {
                    *rail = RailLimits {
                        warm_uv: uv[0],
                        lowest_uv: uv[1],
                        highest_uv: uv[2],
                    };
                }
            }
            ("skip", []) => result.same.skipped += 1,
            ("point", &[first, shown_khz, hub2_khz, gpc2_khz, a, b, c, d]) => {
                let sent = [[a, b], [c, d]].map(|[target_uv, lowest_uv]| PointVoltage {
                    target_uv,
                    lowest_uv,
                });
                let slots = Slots {
                    gpc: gpc.clone(),
                    display: &display,
                };
                let highest = display.iter().map(|point| point.mhz * 1000).max();
                let planned = if gpc2_khz <= LOW_KHZ {
                    LOW_DISPLAY_KHZ
                } else {
                    highest.unwrap()
                };
                for (counts, khz) in [
                    (&mut result.same, shown_khz),
                    (&mut result.planned[first as usize], planned),
                ] {
                    counts.add(choose(&window, &slots, &limits, gpc2_khz, khz), &sent);
                }
                let raised = hub2_khz >= HUB2_RAISED_KHZ;
                let seen = result.clocks.entry((shown_khz, raised));
                let (number, low, high) = seen.or_insert((0, gpc2_khz, gpc2_khz));
                *number += 1;
                *low = gpc2_khz.min(*low);
                *high = gpc2_khz.max(*high);
            }
            _ => panic!("unknown line: {kind}"),
        }
    }
    result
}

#[test]
fn a_made_up_recording_is_counted() {
    // Two GPC points per rail (slots 0 to 3), two display points per rail (slots 4 to 7).
    let text = "# made up
gpc 0 0 2
gpc 1 2 2
display 648 810 4 5
display 1080 1296 6 7
curve
w 0 5
w 2 5
w 4 8
w 8 ff
w 11c 3e8
w 120 927c0
w 1bc 7d0
w 1c0 aae60
w 25c 3e8
w 260 927c0
w 2fc 7d0
w 300 aae60
w 39c 288
w 3a0 927c0
w 43c 288
w 440 927c0
w 4dc 438
w 4e0 92e00
w 57c 438
w 580 927c0
limits 900000 600000 900000 900000 600000 900000
point 1 648000 810000 810000 600000 600000 600000 600000
point 0 1080000 1296000 2000000 700000 606250 700000 600000
point 0 1080000 1296000 2000000 700000 600000 706250 600000
point 0 1080000 1296000 2000001 700000 606250 700000 600000
skip
";
    let result = replay(text);
    let same = Counts {
        points: 4,
        skipped: 1,
        refused: 1,
        equal: 4,
        lower: 1,
        higher: 1,
    };
    assert_eq!(result.same, same);
    // LOGIC of the first point is a step higher then.
    let first = Counts {
        points: 1,
        equal: 1,
        higher: 1,
        ..Counts::default()
    };
    let others = Counts {
        points: 3,
        refused: 1,
        equal: 2,
        lower: 1,
        higher: 1,
        ..first
    };
    assert_eq!(result.planned, [others, first]);
    let clocks = [
        ((648_000, false), (1, 810_000, 810_000)),
        ((1_080_000, true), (3, 2_000_000, 2_000_001)),
    ];
    assert_eq!(result.clocks, BTreeMap::from(clocks));
}

#[test]
#[ignore = "requires recordings of NVIDIA's driver on a P100: NV_RS_GP100_POINTS=file[:file]"]
fn the_choice_is_nvidias_for_every_recorded_point() {
    let files = std::env::var_os("NV_RS_GP100_POINTS").expect("NV_RS_GP100_POINTS is not set");
    let mut results = Vec::new();
    for file in std::env::split_paths(&files) {
        let text = std::fs::read_to_string(&file).expect("the file can be read");
        let result = replay(&text);
        println!("{}: {result:#?}", file.display());
        results.push(result);
    }
    let all_equal = |points| Counts {
        points,
        equal: RAILS * points,
        ..Counts::default()
    };
    for Replay { same, planned, .. } in results {
        assert!(same.points != 0);
        assert_eq!(same, all_equal(same.points));
        // The first point of a start has a lower display clock. All others are NVIDIA's.
        let [others, first] = planned;
        assert_eq!(others, all_equal(others.points));
        assert_eq!((first.refused, first.lower), (0, 0));
    }
}
