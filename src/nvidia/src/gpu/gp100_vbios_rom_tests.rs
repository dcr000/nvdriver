//! Checks of the GP100 table parsers against the two real P100 ROMs on the
//! build machine. The ROMs never enter the repository: each test reads
//! `$HOME/nvdriver-test/vbios/gp100-<card>.rom` (a 1 MiB PROM-window dump,
//! image 0 at offset 0) and passes without checking anything when the file
//! is missing. The tests print table shapes and counts only.

extern crate std;

use super::{
    gp100_clock_tables as clock,
    gp100_vbios_tables::{Gp100Rom, Gp100Tables},
    gp100_voltage as volt, gp107_clock_domains, gp107_clock_programs, gp107_clock_pstate,
    gp107_clock_thermal, gp107_clock_vfe,
};
use std::{format, println, string::String, vec::Vec};

fn read_rom(card: &str) -> Option<Vec<u8>> {
    let home = std::env::var("HOME").ok()?;
    let rom = std::fs::read(format!("{home}/nvdriver-test/vbios/gp100-{card}.rom")).ok()?;
    assert!(
        rom.len() >= 0x10000 && rom[..2] == [0x55, 0xaa],
        "{card}: not a ROM image"
    );
    Some(rom)
}

/// Which GP107 parsers accept the ROM as they are (`from_rom` only).
fn gp107_acceptance(rom: &[u8]) -> String {
    format!(
        "domains {} programs {} pstate {} vfe {} thermal {}",
        gp107_clock_domains::ClockDomains::from_rom(rom).is_ok(),
        gp107_clock_programs::ClockPrograms::from_rom(rom).is_ok(),
        gp107_clock_pstate::ClockPstates::from_rom(rom).is_ok(),
        gp107_clock_vfe::ClockVfe::from_rom(rom).is_ok(),
        gp107_clock_thermal::ClockThermal::from_rom(rom).is_ok(),
    )
}

/// Every parser succeeds and the facts known for both cards hold. Returns
/// the controller stride and base-clock header size, which differ.
fn check(card: &str, rom: &[u8]) -> (u8, u8) {
    let image = Gp100Rom::new(rom).unwrap_or_else(|e| panic!("{card}: BIT: {e:?}"));
    let tables = Gp100Tables::from_rom(&image).unwrap_or_else(|e| panic!("{card}: {e:?}"));

    // Voltage: seven GPIO VID lines, no VID PWM entry, split rail.
    assert_eq!(tables.gpio.vid_mask, 0x7f, "{card}");
    let voltage = &tables.voltage;
    assert_eq!(voltage.domain_hal, volt::DOMAIN_HAL_SPLIT_RAIL, "{card}");
    assert_eq!(voltage.device_count(), 2, "{card}");
    let pwm = voltage
        .device_for_domain(volt::DOMAIN_SRAM)
        .expect("PWM device");
    assert_eq!(
        (pwm.index, pwm.kind, pwm.volt_domain),
        (1, volt::DEVICE_PSV, 1)
    );
    assert_eq!((pwm.frequency_hz, pwm.pwm_period()), (675_000, Some(160)));
    assert_eq!((pwm.min_uv, pwm.max_uv), (300_000, 1_300_000));
    assert_eq!((pwm.base_uv, pwm.scale_uv), (300_000, 1_000_000));
    assert_eq!(pwm.pwm_registers(), Some((0x20348, 0x2034c)));
    let logic = voltage
        .device_for_domain(volt::DOMAIN_LOGIC)
        .expect("logic device");
    assert_eq!((logic.index, logic.kind), (0, volt::DEVICE_TYPE_1));
    assert_eq!(voltage.policy.kind, volt::POLICY_SPLIT_RAIL_MULTI_STEP);

    // Clocks: ten domains, the GPC master (domain 0) on FLL programs,
    // nine FLLs of which six on domain 0, eight VINs, nine controllers.
    let clocks = &tables.clocks;
    let domains = &clocks.domains;
    assert_eq!(domains.domains().len(), clock::DOMAIN_COUNT);
    assert_eq!(
        (
            domains.count(clock::MASTER),
            domains.count(clock::SLAVE),
            domains.count(clock::FIXED)
        ),
        (2, 4, 4),
        "{card}"
    );
    let gpc = domains.get(0).expect("domain 0");
    assert_eq!(gpc.usage, clock::MASTER);
    assert_eq!(clocks.programs.domain_source(gpc), Some(clock::SOURCE_FLL));
    assert_eq!(
        (clocks.flls.count(), clocks.flls.count_on(0)),
        (9, 6),
        "{card}"
    );
    assert_eq!(clocks.vins.count(), 8, "{card}");
    assert_eq!(clocks.controllers.count(), 9, "{card}");
    let gpc_ids: Vec<u8> = clocks
        .controllers
        .controllers()
        .filter(|c| c.domain == 0)
        .map(|c| c.id)
        .collect();
    assert_eq!(gpc_ids, [3, 4, 5, 6, 7, 8], "{card}: GPC0..5 controllers");

    // Performance: one P-state (level 15), the VFE and fuse tables, one GPU
    // thermal device.
    assert_eq!(tables.pstates.enabled().count(), 1, "{card}");
    assert_eq!(tables.pstates.initial_level, 15, "{card}");
    assert_eq!(
        (tables.vfe.variable_count(), tables.vfe.equation_count()),
        (8, 100)
    );
    assert_eq!(tables.vfe.variable_types(), [0, 0, 1, 1, 3, 3, 0], "{card}");
    assert_eq!(tables.vfe.equation_types(), [22, 60, 4, 12, 2, 0], "{card}");
    assert_eq!(
        (tables.vfe.field_count(), tables.vfe.field_register_count()),
        (8, 7)
    );
    assert_eq!(tables.thermal.gpu_devices(), 1, "{card}");
    // Thermal channel header: GPU average channel 0, GPU max channel 1, and no board, memory
    // or power-supply channel (0xff). The board has no memory temperature sensor in its VBIOS,
    // which is why the GP100 thermal channel answer lists no memory channel.
    assert_eq!(
        tables.thermal.channel_header,
        [0, 1, 0xff, 0xff, 0xff],
        "{card}"
    );
    assert_eq!(tables.thermal.enabled_channels(), 2, "{card}");

    println!(
        "{card}: domains M{} S{} F{} hal {} | programs {} (gpc source {:?}) | flls {} ({} on 0) \
         | vins {} | controllers {} stride {} | pstates {}/{} | base clocks {}/{} header {:#x} \
         | vfe {} vars {} eqs | fields {}/{} | therm devices {} channels {}/{} | volt devices {} rails 2",
        domains.count(clock::MASTER),
        domains.count(clock::SLAVE),
        domains.count(clock::FIXED),
        domains.hal,
        clocks.programs.programs().len(),
        clocks.programs.domain_source(gpc),
        clocks.flls.count(),
        clocks.flls.count_on(0),
        clocks.vins.count(),
        clocks.controllers.count(),
        clocks.controllers.stride,
        tables.pstates.enabled().count(),
        tables.pstates.rows(),
        tables.base_clocks.enabled_rows(),
        tables.base_clocks.row_count(),
        tables.base_clocks.header_size,
        tables.vfe.variable_count(),
        tables.vfe.equation_count(),
        tables.vfe.field_count(),
        tables.vfe.field_register_count(),
        tables.thermal.device_rows(),
        tables.thermal.enabled_channels(),
        tables.thermal.channel_rows(),
        voltage.device_count(),
    );
    println!("{card}: GP107 parsers accept: {}", gp107_acceptance(rom));
    (clocks.controllers.stride, tables.base_clocks.header_size)
}

#[test]
fn gp100_rom_card_0a_parses() {
    let Some(rom) = read_rom("0a") else {
        return;
    };
    // BIOS 86.00.41.00.06: 34-byte controllers, 0x10-byte base-clock header.
    assert_eq!(check("0a", &rom), (34, 0x10));
}

#[test]
fn gp100_rom_card_09_parses() {
    let Some(rom) = read_rom("09") else {
        return;
    };
    // BIOS 86.00.4d.00.01: 42-byte controllers, 0x12-byte base-clock header.
    assert_eq!(check("09", &rom), (42, 0x12));
}

/// The chip SKU NVIDIA's driver prints in "GPU Part Number" (15F8-892-A1 on both cards) is the
/// one the BIT `i` string gives, read the way the driver reads it (through the PROM window).
#[test]
fn gp100_rom_chip_sku_is_892() {
    for card in ["0a", "09"] {
        let Some(rom) = read_rom(card) else {
            continue;
        };
        let prom = |addr: u64| {
            let at = (addr - 0x30_0000) as usize;
            u32::from_le_bytes(rom[at..at + 4].try_into().unwrap())
        };
        assert_eq!(
            crate::rmapi::nvml_ctrl::read_prom_chip_sku(prom),
            Some(*b"892\0"),
            "{card}"
        );
    }
}

/// The InfoROM flash file system of both cards gives what NVIDIA's driver prints:
/// image version H400.0201.00.xx, a 900-2H400 board part number, a serial number,
/// and object versions OBD 1.1 ("OEM Object"), ECC 4.1, no PWR object. Nothing
/// card-specific is printed.
#[test]
fn gp100_rom_inforom_file_system() {
    use super::gp100_inforom::{read_into, Gp100InfoRom};
    for card in ["0a", "09"] {
        let Some(rom) = read_rom(card) else {
            continue;
        };
        let prom = |addr: u64| {
            let at = (addr - 0x30_0000) as usize;
            rom.get(at..at + 4)
                .map_or(u32::MAX, |w| u32::from_le_bytes(w.try_into().unwrap()))
        };
        let mut ir = Gp100InfoRom::EMPTY;
        assert!(read_into(prom, &mut ir), "{card}: no InfoROM file system");
        let mut version = [0u8; 16];
        assert!(ir.image_version_into(&mut version), "{card}: IMG");
        assert_eq!(&version[..13], b"H400.0201.00.", "{card}");
        let obd = ir.obd().expect("OBD");
        assert_eq!(&obd[79..89], b"900-2H400-", "{card}");
        let serial = &obd[36..52];
        let len = serial.iter().position(|&b| b == 0).unwrap_or(16);
        assert!(
            len >= 8 && serial[..len].iter().all(u8::is_ascii_alphanumeric),
            "{card}: serial number field"
        );
        assert_eq!(&obd[12..32], b"Tesla P100-PCIE-16GB", "{card}");
        assert_eq!(ir.object_version(b"OBD"), Some((1, 1)), "{card}");
        assert_eq!(ir.object_version(b"ECC"), Some((4, 1)), "{card}");
        assert_eq!(ir.object_version(b"EEN"), Some((1, 0)), "{card}");
        assert_eq!(ir.object_version(b"PBL"), Some((3, 0)), "{card}");
        assert_eq!(ir.object_version(b"PWR"), None, "{card}");
        println!("{card}: InfoROM read, {} objects", ir.version_count);
    }
}

/// "Max Clocks: Graphics" is the P0 GPC maximum of the P-state table: domain 0 stores
/// GPC2CLK 2657 MHz on both cards, half of it is 1328.5 MHz, and NVIDIA's driver prints
/// 1328 MHz. The PROM-window reader and the table parser agree.
#[test]
fn gp100_rom_p0_gpc_max_is_1328_mhz() {
    for card in ["0a", "09"] {
        let Some(rom) = read_rom(card) else {
            continue;
        };
        let image = Gp100Rom::new(&rom).unwrap();
        let tables = Gp100Tables::from_rom(&image).unwrap();
        let p0 = tables.pstates.by_level(15).expect("P0");
        assert_eq!(p0.clocks[0].max_mhz, 2657, "{card}");
        // Video is domain 4 (P0 nominal 1670, the idle point NVIDIA's driver asks of PMU
        // domain 0x8000), also 2657: "Max Clocks: Video 1328 MHz".
        assert_eq!(
            (p0.clocks[4].nominal_mhz, p0.clocks[4].max_mhz),
            (1670, 2657),
            "{card}"
        );
        let prom = |addr: u64| {
            let at = (addr - 0x30_0000) as usize;
            u32::from_le_bytes(rom[at..at + 4].try_into().unwrap())
        };
        assert_eq!(
            crate::rmapi::nvml_ctrl::read_prom_gp100_gpc_max_khz(prom),
            Some(1_328_500),
            "{card}"
        );
        assert_eq!(
            crate::rmapi::nvml_ctrl::read_prom_gp100_p0_max_khz(
                prom,
                crate::rmapi::nvml_ctrl::GP100_VIDEO_DOMAIN
            ),
            Some(1_328_500),
            "{card}"
        );
    }
}
