extern crate std;

use super::*;
use std::vec;

/// The mask is the 2x domains, no 1x GPC/XBAR/SYS/HUB and no NVDCLK.
#[test]
fn the_domains_are_the_doubled_ones() {
    let bits = [
        MCLK, 0x20, GPC2CLK, LTC2CLK, XBAR2CLK, SYS2CLK, HUB2CLK, 0x4_0000, 0x8_0000, 0x20_0000,
    ];
    assert_eq!(bits.iter().fold(0, |mask, bit| mask | bit), DOMAINS_ALL);
    assert_eq!(DOMAINS_ALL & 0xf, 0);
    assert_eq!(DOMAINS_ALL & 0x10_0000, 0);
    assert_eq!(DOMAINS_PROGRAMMABLE & !DOMAINS_ALL, 0);
    assert_eq!(domains(0), Some(DOMAINS_ALL));
    assert_eq!(domains(1), Some(DOMAINS_PROGRAMMABLE));
    assert_eq!(domains(2), None);
}

#[test]
fn graphics_is_gpc2clk_at_half() {
    assert_eq!(public_domain(1), Some((GPC2CLK, 1, 50)));
    assert_eq!(public_domain(4), Some((MCLK, 1, 100)));
    assert_eq!(public_domain(8), Some((SYS2CLK, 0, 50)));
    assert_eq!(public_domain(2), None);
    // nvidia-smi's view: half of GPC2CLK.
    assert_eq!(BOOST_GPC2_KHZ * 50 / 100, 1_328_500);
    assert_eq!(BASE_GPC2_KHZ * 50 / 100, 1_189_500);
    assert_eq!(doubled(1_328_500), BOOST_GPC2_KHZ);
    assert_eq!(virtual_pstate_index(0x400), Some(2));
    assert_eq!(virtual_pstate_index(0x800), None);
}

/// The domains info carries the same masks and the recorded words.
#[test]
fn the_domains_info_is_the_recorded_answer() {
    let mut out = vec![0xa5u8; 10800];
    assert!(domains_info(&mut out));
    let word = |offset: usize| u32::from_le_bytes(out[offset..offset + 4].try_into().unwrap());
    assert_eq!(
        (word(0x10), word(0x14)),
        (DOMAINS_ALL, DOMAINS_PROGRAMMABLE)
    );
    assert_eq!(
        (word(0x34), word(0x184), word(0x574)),
        (GPC2CLK, XBAR2CLK, SYS2CLK)
    );
    let nonzero = (0..10800)
        .step_by(4)
        .filter(|&offset| word(offset) != 0)
        .count();
    assert_eq!(nonzero, DOMAINS_INFO_WORDS.len());
    assert!(DOMAINS_INFO_WORDS.iter().all(|&(offset, _)| offset < 4096));
    assert!(!domains_info(&mut vec![0u8; 10799]));
}

fn word(out: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(out[offset..offset + 4].try_into().unwrap())
}

/// Nonzero words of `out`.
fn nonzero(out: &[u8]) -> usize {
    (0..out.len())
        .step_by(4)
        .filter(|&o| word(out, o) != 0)
        .count()
}

/// The P0 entries follow the domain order of `0x20809019` (the domain word of each of its
/// entries); the plan domains' status maxima are the highest clocks NVIDIA's points set.
#[test]
fn the_pstate_entries_follow_the_domains_info() {
    let domain = |index: usize| {
        let (_, word) = DOMAINS_INFO_WORDS
            .iter()
            .copied()
            .find(|&(offset, _)| offset == 0x34 + 0x150 * index)
            .unwrap();
        word
    };
    for (index, clock) in PSTATE_P0.iter().enumerate() {
        assert_eq!(clock.domain, domain(index), "entry {index}");
        assert!(clock.min_khz <= clock.nominal_khz && clock.nominal_khz <= clock.max_khz);
        assert!(clock.status_max_khz <= clock.max_khz);
    }
    let stock = crate::gpu::gp100_operating_point::STOCK_MAX_KHZ;
    let plan = crate::gpu::gp100_operating_point::DOMAINS;
    for (k, &dom) in plan.iter().enumerate() {
        let clock = PSTATE_P0.iter().find(|clock| clock.domain == dom).unwrap();
        assert_eq!(clock.status_max_khz, stock[k]);
    }
    // nvidia-smi's "Max Clocks": graphics and video half of 2657000, memory 715000.
    assert_eq!(PSTATE_P0[0].max_khz / 2, 1_328_500);
    assert_eq!(PSTATE_P0[3].max_khz, VPSTATE_MCLK_KHZ);
    assert_eq!(PSTATE_P0[4].max_khz / 2, 1_328_500);
}

#[test]
fn the_pstate_answers_carry_the_entries() {
    let mut info = vec![0xa5u8; PSTATES_INFO_BYTES];
    assert!(pstates_info(&mut info));
    let mut status = vec![0xa5u8; PSTATES_STATUS_BYTES];
    assert!(pstates_status(&mut status));
    for (index, clock) in PSTATE_P0.iter().enumerate() {
        let at = PSTATES_INFO_P0 + index * PSTATE_STRIDE;
        assert_eq!(word(&info, at), clock.flags);
        let max = (word(&info, at + 12), word(&info, at + 16));
        assert_eq!(max, (clock.max_khz, clock.max_khz));
        let at = PSTATES_STATUS_P0 + index * PSTATE_STRIDE;
        let fixed = clock.flags == 3;
        let second = if fixed { 0 } else { clock.status_max_khz };
        let max = (word(&status, at + 12), word(&status, at + 16));
        assert_eq!(max, (clock.max_khz, second));
    }
    assert_eq!(nonzero(&info), 8 + 10 * 7);
    assert!(!pstates_info(&mut vec![0u8; PSTATES_INFO_BYTES - 1]));
    assert!(!pstates_status(&mut vec![0u8; PSTATES_STATUS_BYTES - 1]));
}

#[test]
fn a060_and_the_units_carry_the_domains() {
    let mut a060 = vec![0xa5u8; 28];
    assert!(pstates_a060(&mut a060));
    assert_eq!(word(&a060, 0x10), 0x0029_f010);
    assert!(!pstates_a060(&mut [0u8; 27]));
    let mut units = vec![0xa5u8; UNITS_BYTES];
    assert!(units_info(&mut units));
    let domain = |i: usize| word(&units, UNITS_FIRST + i * UNIT_STRIDE + 12);
    let domains: vec::Vec<u32> = (0..UNITS.len()).map(domain).collect();
    let gpc = domains.iter().filter(|&&d| d == GPC2CLK).count();
    assert_eq!(gpc, 6);
    assert_eq!(domains[6..], [LTC2CLK, XBAR2CLK, SYS2CLK]);
    assert_eq!(word(&units, UNITS_FIRST + UNITS.len() * UNIT_STRIDE), 0);
    assert!(!units_info(&mut vec![0u8; UNITS_BYTES - 1]));
}

/// The clocks shown for a held rung are half of its GPC2, XBAR2 and SYS2 clocks.
#[test]
fn the_shown_clocks_are_half_the_rung_s() {
    let rung = [2_379_000, 2_379_000, 2_328_000, 2_151_000];
    assert_eq!(shown_clocks(Some(rung)), [1_189_500, 1_189_500, 1_075_500]);
    assert_eq!(doubled(shown_clocks(Some(rung))[2]), 2_151_000);
    assert_eq!(shown_clocks(None), [0; 3]);
}
