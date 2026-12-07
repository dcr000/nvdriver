//! GP100 VBIOS-derived PMU VOLT board-object SET payloads.
//!
//! Three pure builders over a card's own VBIOS, one per R580 VOLT record the
//! clock plan replays today from a private per-card image (`gp100_replay`
//! `IMAGE_ENTRIES` #17..#19, PMU unit 0x0e):
//!
//! - voltage device, R580 class 0x13, payload 0x810 bytes,
//! - voltage rail, R580 class 0x12, payload 0xa20 bytes,
//! - voltage policy, R580 class 0x14, payload 0x410 bytes.
//!
//! Wire layout: the R580 board-object group header the replay stores (one
//! byte type, one byte 0xff, the class, the object count and a 32-bit object
//! mask), then one object per VBIOS entry, laid out per nvgpu's sibling PMU
//! interface (`gpmuifvolt.h` / `gpmuifboardobj.h`, OE4T linux-nvgpu commit
//! `c9d4df28`) with the R580 class ids. Fields with no VBIOS input (runtime
//! state, calibration, PWM source) are zero - they are listed below and must
//! not be fabricated; dcr000's comparison against the recorded R580 captures
//! decides the remaining offsets. Unverified placements carry `PROVISIONAL`
//! markers.

use super::gp100_vbios_tables::{Gp100Rom, Result, Table};
use super::gp100_voltage::{
    gpio_voltage, VoltageDevice, VoltageTables, DEVICE_PSV, DEVICE_TYPE_1,
    VID_PWM_SOURCE_HZ,
};
extern crate alloc;
use alloc::vec::Vec;

/// R580 PMU VOLT record payload sizes (`gp100_replay::IMAGE_ENTRIES`).
pub const DEVICE_SET_BYTES: usize = 0x810;
pub const RAIL_SET_BYTES: usize = 0xa20;
pub const POLICY_SET_BYTES: usize = 0x410;

/// R580 PMU class ids (`gp100_replay`, records #17..#19).
pub const VOLT_DEVICE_CLASS: u8 = 0x13;
pub const VOLT_RAIL_CLASS: u8 = 0x12;
pub const VOLT_POLICY_CLASS: u8 = 0x14;

/// Board-object group header: type, 0xff, class, object count, 32-bit mask
/// (`gp100_replay` group decode). PROVISIONAL: the type byte is nvgpu's
/// `BOARDOBJ_CMD_GRP_SET` value; not observed in an R580 capture.
pub const GROUP_TYPE_SET: u8 = 0x01;
const GROUP_HEADER_BYTES: usize = 8;
const SUPER_BYTES: usize = 2;

/// PROVISIONAL sizes from nvgpu `ctrlvolt.h` (not observed in R580 captures).
const VID_VSEL_MAX: usize = 16;
const RAIL_DELTA_MAX: usize = 4;

/// PROVISIONAL: the PWM source enum byte has no VBIOS input on the P100
/// images (the 108 MHz source is a measured host constant, not a VBIOS
/// field); left zero for dcr000's comparison to resolve.
const PWM_SOURCE_UNSET: u32 = 0;

fn header(out: &mut [u8], class: u8, count: u8, mask: u32) {
    out[0] = GROUP_TYPE_SET;
    out[1] = 0xff;
    out[2] = class;
    out[3] = count;
    out[4..8].copy_from_slice(&mask.to_le_bytes());
}

fn put_u32(out: &mut [u8], at: usize, value: u32) {
    out[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn put_i32(out: &mut [u8], at: usize, value: i32) {
    out[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn device_object(
    out: &mut [u8],
    at: usize,
    device: &VoltageDevice,
    gpio: Option<&super::gp100_voltage::GpioVoltage>,
) {
    out[at] = VOLT_DEVICE_CLASS;
    out[at + 1] = device.index;
    put_u32(out, at + 2, u32::from(device.settle_time_us));
    put_u32(out, at + 6, device.min_uv);
    put_u32(out, at + 10, device.max_uv);
    // The VBIOS scale is the per-step voltage delta; the object carries its
    // magnitude here and its signed form in the offset-scale field below.
    put_u32(out, at + 14, device.scale_uv.unsigned_abs());
    match device.kind {
        DEVICE_TYPE_1 => {
            put_i32(out, at + 18, device.base_uv as i32);
            put_i32(out, at + 22, device.scale_uv);
            // PROVISIONAL: gpio_pin indexed by VSEL, filled from the DCB VID
            // line numbers; the R580 ordering of the seven lines into this
            // array is not observed. With no parsed GPIO table (e.g. a ROM
            // whose DCB pointer this parser does not resolve) the pins stay
            // 0xff and only the VID mask is filled.
            out[at + 26..at + 26 + VID_VSEL_MAX].fill(0xff);
            if let Some(gpio) = gpio {
                for (vid, slot) in gpio.vids.iter().enumerate() {
                    if let Some(entry) = slot {
                        out[at + 26 + vid] = entry.line;
                    }
                }
            }
            out[at + 26 + VID_VSEL_MAX] = device.vid_mask().unwrap_or(0);
        }
        DEVICE_PSV => {
            // PROVISIONAL: the period rule uses the measured 108 MHz VID-PWM
            // source (gp100_voltage::VID_PWM_SOURCE_HZ), a host constant, not
            // a VBIOS field; the source enum byte stays unset.
            put_u32(out, at + 18, VID_PWM_SOURCE_HZ / device.frequency_hz);
            put_i32(out, at + 22, device.base_uv as i32);
            put_i32(out, at + 26, device.scale_uv);
            put_u32(out, at + 30, PWM_SOURCE_UNSET);
        }
        _ => unreachable!("device kind validated by gp100_voltage"),
    }
}

fn device_object_bytes(kind: u8) -> usize {
    SUPER_BYTES + 16 + match kind {
        DEVICE_TYPE_1 => 8 + VID_VSEL_MAX + 1,
        DEVICE_PSV => 16,
        _ => 0,
    }
}

fn rail_object(out: &mut [u8], at: usize, tables: &VoltageTables, index: usize) {
    let rail = &tables.rails()[index];
    let device = tables.device_for_domain(index as u8);
    let device_index = device.map_or(0xff, |d| d.index);
    out[at] = VOLT_RAIL_CLASS;
    out[at + 1] = rail.index;
    out[at + 2] = rail.vfe_equations[0];
    out[at + 3] = rail.vfe_equations[1];
    out[at + 4] = rail.vfe_equations[2];
    out[at + 5] = rail.vfe_equations[4];
    out[at + 6] = rail.vfe_equations[5];
    out[at + 7] = rail.power_equation;
    out[at + 8] = device_index;
    out[at + 9] = device_index;
    // PROVISIONAL: the VBIOS boot-voltage equation (byte 8) in nvgpu's
    // `volt_scale_exp_pwr_equ_idx` slot; not observed in an R580 capture.
    out[at + 10] = rail.vfe_equations[3];
    put_u32(out, at + 11, device.map_or(0, |d| 1u32 << d.index));
    // No VBIOS input: the four delta slots stay zero.
    let deltas = at + 15;
    out[deltas..deltas + 4 * RAIL_DELTA_MAX].fill(0);
}

fn policy_object(out: &mut [u8], at: usize, tables: &VoltageTables) {
    let policy = &tables.policy;
    out[at] = VOLT_POLICY_CLASS;
    out[at + 1] = 0;
    // PROVISIONAL: nvgpu names these rail indices; on the P100 images the
    // policy's master/slave domains select rails 0 and 1.
    out[at + 2] = policy.master_domain;
    out[at + 3] = policy.slave_domain;
    out[at + 4] = policy.delta_min_equation;
    out[at + 5] = policy.delta_max_equation;
    // No VBIOS input: the delta offsets stay zero.
    put_i32(out, at + 6, 0);
    put_i32(out, at + 10, 0);
    out[at + 14..at + 16].copy_from_slice(&policy.settle_time_intermediate_us.to_le_bytes());
}

/// Builds the 0x810-byte voltage-device SET payload from the card's VBIOS.
pub fn volt_device_set(rom: &[u8]) -> Result<Vec<u8>> {
    let rom = Gp100Rom::new(rom)?;
    let gpio = gpio_voltage(&rom).ok();
    let tables = VoltageTables::from_rom(&rom)?;
    let mut out = Vec::new();
    out.resize(DEVICE_SET_BYTES, 0);
    let mask = tables
        .devices_iter()
        .fold(0u32, |m, d| m | (1u32 << d.index));
    header(&mut out, VOLT_DEVICE_CLASS, tables.device_count(), mask);
    let mut at = GROUP_HEADER_BYTES;
    for device in tables.devices_iter() {
        let size = device_object_bytes(device.kind);
        if at + size > DEVICE_SET_BYTES {
            return Err(super::gp100_vbios_tables::Error::Record(
                Table::VoltDevice,
                device.index,
            ));
        }
        device_object(&mut out, at, device, gpio.as_ref());
        at += size;
    }
    Ok(out)
}

/// Builds the 0xa20-byte voltage-rail SET payload from the card's VBIOS.
pub fn volt_rail_set(rom: &[u8]) -> Result<Vec<u8>> {
    let rom = Gp100Rom::new(rom)?;
    let tables = VoltageTables::from_rom(&rom)?;
    const OBJECT_BYTES: usize = SUPER_BYTES + 9 + 4 + 4 * RAIL_DELTA_MAX;
    let mut out = Vec::new();
    out.resize(RAIL_SET_BYTES, 0);
    // The group mask covers the two rails this table always emits
    // (gp100_voltage enforces exactly LOGIC and SRAM, indices 0 and 1),
    // independent of the device indices.
    header(&mut out, VOLT_RAIL_CLASS, 2, 0b11);
    for index in 0..2 {
        let at = GROUP_HEADER_BYTES + index * OBJECT_BYTES;
        rail_object(&mut out, at, &tables, index);
    }
    Ok(out)
}

/// Builds the 0x410-byte voltage-policy SET payload from the card's VBIOS.
pub fn volt_policy_set(rom: &[u8]) -> Result<Vec<u8>> {
    let rom = Gp100Rom::new(rom)?;
    let tables = VoltageTables::from_rom(&rom)?;
    let mut out = Vec::new();
    out.resize(POLICY_SET_BYTES, 0);
    header(&mut out, VOLT_POLICY_CLASS, 1, 0b1);
    policy_object(&mut out, GROUP_HEADER_BYTES, &tables);
    Ok(out)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::super::gp100_vbios_tables::fixture::Image;
    use super::*;

    fn image() -> Image {
        let mut image = Image::new();
        super::super::gp100_voltage::tests::install(&mut image);
        image
    }

    fn word(out: &[u8], at: usize) -> u32 {
        u32::from_le_bytes(out[at..at + 4].try_into().unwrap())
    }

    #[test]
    fn builders_are_deterministic_and_sized() {
        let image = image();
        for (build, size) in [
            (volt_device_set as fn(&[u8]) -> Result<Vec<u8>>, DEVICE_SET_BYTES),
            (volt_rail_set, RAIL_SET_BYTES),
            (volt_policy_set, POLICY_SET_BYTES),
        ] {
            let a = build(&image.rom).unwrap();
            let b = build(&image.rom).unwrap();
            assert_eq!(a.len(), size);
            assert_eq!(a, b);
        }
    }

    #[test]
    fn device_payload_carries_the_two_devices() {
        let image = image();
        let out = volt_device_set(&image.rom).unwrap();
        assert_eq!(&out[0..4], &[GROUP_TYPE_SET, 0xff, VOLT_DEVICE_CLASS, 2]);
        assert_eq!(word(&out, 4), 0b11);
        // LOGIC device (type 1): index 0, VID step 6250, base 1.2 V, GPIO
        // VID lines 0 and 1 from the fixture DCB.
        assert_eq!(&out[8..10], &[VOLT_DEVICE_CLASS, 0]);
        assert_eq!(word(&out, 8 + 14), 6250);
        assert_eq!(word(&out, 8 + 18), 1_200_000);
        assert_eq!(out[8 + 26], 0);
        assert_eq!(out[8 + 27], 1);
        assert_eq!(out[8 + 26 + 2], 0xff);
        assert_eq!(out[8 + 26 + VID_VSEL_MAX], 0x7f);
        // SRAM device (PSV): index 1, 675 kHz, raw period 160.
        let psv_at = 8 + device_object_bytes(DEVICE_TYPE_1);
        assert_eq!(&out[psv_at..psv_at + 2], &[VOLT_DEVICE_CLASS, 1]);
        assert_eq!(word(&out, psv_at + 6), 300_000);
        assert_eq!(word(&out, psv_at + 18), VID_PWM_SOURCE_HZ / 675_000);
    }

    #[test]
    fn rail_payload_carries_the_equation_indices() {
        let image = image();
        let out = volt_rail_set(&image.rom).unwrap();
        assert_eq!(&out[0..4], &[GROUP_TYPE_SET, 0xff, VOLT_RAIL_CLASS, 2]);
        // Rail 0: fixture first=0, so rel 0, alt 0xff, ov 1, vmin 1,
        // margin 0xff, pwr 0; device mask bit 0.
        assert_eq!(&out[8..12], &[VOLT_RAIL_CLASS, 0, 0, 0xff]);
        assert_eq!(&out[12..16], &[1, 1, 0xff, 0]);
        assert_eq!(word(&out, 8 + 11), 0b1);
        assert!(out[8 + 15..8 + 15 + 4 * RAIL_DELTA_MAX].iter().all(|&b| b == 0));
    }

    #[test]
    fn policy_payload_carries_the_split_rail_policy() {
        let image = image();
        let out = volt_policy_set(&image.rom).unwrap();
        assert_eq!(&out[0..4], &[GROUP_TYPE_SET, 0xff, VOLT_POLICY_CLASS, 1]);
        assert_eq!(&out[8..12], &[VOLT_POLICY_CLASS, 0, 0, 1]);
        assert_eq!(&out[12..14], &[0, 1]);
        assert_eq!(word(&out, 8 + 6), 0);
        assert_eq!(
            u16::from_le_bytes(out[8 + 14..8 + 16].try_into().unwrap()),
            0x80
        );
    }

    /// A ROM whose GPIO table does not parse still builds the device payload:
    /// the pins stay 0xff and only the VID mask is filled.
    #[test]
    fn device_payload_builds_without_gpio() {
        let mut image = image();
        image.gpio(0);
        let out = volt_device_set(&image.rom).unwrap();
        assert_eq!(&out[0..4], &[GROUP_TYPE_SET, 0xff, VOLT_DEVICE_CLASS, 2]);
        assert!(out[8 + 26..8 + 26 + VID_VSEL_MAX].iter().all(|&b| b == 0xff));
        assert_eq!(out[8 + 26 + VID_VSEL_MAX], 0x7f);
    }

    /// A board with an alternate-reliability-limit equation (Quadro GP100
    /// shape) parses, and the rail payload carries the index.
    #[test]
    fn rail_with_alternate_limit_parses() {
        let mut image = Image::new();
        super::super::gp100_voltage::tests::install_alt_rel(&mut image);
        let out = volt_rail_set(&image.rom).unwrap();
        assert_eq!(out[8 + 3], 2, "alt-rel slot carries the index");
    }

    /// A board with VID PWM GPIO entries (PH402-variant shape, both 0x81
    /// and 0x82 tags) parses; the first PWM entry is recorded and the
    /// device payload still builds.
    #[test]
    fn gpio_with_vid_pwm_parses() {
        let mut image = Image::new();
        super::super::gp100_voltage::tests::install_vid_pwm(&mut image);
        let rom = super::super::gp100_vbios_tables::Gp100Rom::new(&image.rom).unwrap();
        let gpio = super::super::gp100_voltage::gpio_voltage(&rom).unwrap();
        assert_eq!(gpio.pwm.map(|p| p.func), Some(0x81));
        assert_eq!(gpio.vid_mask, 0x03);
        let out = volt_device_set(&image.rom).unwrap();
        assert_eq!(out[8 + 26 + VID_VSEL_MAX], 0x7f);
    }

    /// A save layout with image 0 at a nonzero offset (an nvflash-style
    /// header before the PCI image, as on the owner VBIOS save) builds the
    /// same payloads as the zero-based PROM-window layout: all BIT pointers
    /// are image-relative and the base translation is generic.
    #[test]
    fn image0_relocated_builds_identical_payloads() {
        let image = image();
        let before = [
            volt_device_set(&image.rom).unwrap(),
            volt_rail_set(&image.rom).unwrap(),
            volt_policy_set(&image.rom).unwrap(),
        ];
        const BASE: usize = 0xa00;
        let mut relocated = std::vec![0u8; BASE];
        relocated.extend_from_slice(&image.rom);
        // A PCI image header at BASE with its PCIR signature in the unused
        // space before the fixture's BIT table (0x30 is zero in the fixture).
        relocated[BASE..BASE + 2].copy_from_slice(&[0x55, 0xaa]);
        relocated[BASE + 0x18..BASE + 0x1a].copy_from_slice(&0x30u16.to_le_bytes());
        relocated[BASE + 0x30..BASE + 0x34].copy_from_slice(b"PCIR");
        let after = [
            volt_device_set(&relocated).unwrap(),
            volt_rail_set(&relocated).unwrap(),
            volt_policy_set(&relocated).unwrap(),
        ];
        assert_eq!(before, after);
    }

    /// Offline corpus probe: parses every ROM in GP100_VOLT_ROM_DIR and
    /// prints, per file, the BIT, GPIO and full-table parse results, so a
    /// corpus sweep shows exactly which parser stage rejects which image.
    /// Ignored by default; never writes GPU state.
    #[test]
    #[ignore]
    fn probe_rom_directory() {
        use std::format;
        use std::string::String;
        let dir = std::env::var("GP100_VOLT_ROM_DIR").expect("GP100_VOLT_ROM_DIR");
        let mut names: std::vec::Vec<_> = std::fs::read_dir(&dir)
            .expect("read dir")
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|e| e == "rom" || e == "bin"))
            .collect();
        names.sort();
        for path in names {
            let rom = match std::fs::read(&path) {
                Ok(r) => r,
                Err(e) => {
                    std::eprintln!("{:?}: unreadable {e:?}", path.file_name().unwrap());
                    continue;
                }
            };
            let parsed = super::super::gp100_vbios_tables::Gp100Rom::new(&rom);
            let (gpio, tables) = match &parsed {
                Ok(p) => (
                    format!(
                        "{:?}",
                        super::super::gp100_voltage::gpio_voltage(p).map(|_| ())
                    ),
                    format!(
                        "{:?}",
                        super::super::gp100_vbios_tables::Gp100Tables::from_rom(p).map(|_| ())
                    ),
                ),
                Err(e) => (format!("-"), format!("{e:?}")),
            };
            std::eprintln!(
                "{:?}: BIT {:?} | gpio {gpio} | tables {tables}",
                path.file_name().unwrap(),
                parsed.map(|_| ())
            );
        }
    }

    /// Offline diagnostic: builds the three payloads from the ROM path in
    /// GP100_VOLT_ROM and writes them to GP100_VOLT_OUT_DIR for byte
    /// comparison against a recorded R580 capture. Also reports the
    /// GPIO-table and full-table parse results. Ignored by default;
    /// never writes GPU state.
    #[test]
    #[ignore]
    fn emit_volt_payloads_from_rom() {
        use std::format;
        use std::string::String;
        use std::io::Write;
        let rom_path = std::env::var("GP100_VOLT_ROM").expect("GP100_VOLT_ROM");
        let out_dir = std::env::var("GP100_VOLT_OUT_DIR").expect("GP100_VOLT_OUT_DIR");
        std::fs::create_dir_all(&out_dir).expect("output directory");
        let rom = std::fs::read(&rom_path).expect("read ROM");
        let parsed = super::super::gp100_vbios_tables::Gp100Rom::new(&rom);
        match &parsed {
            Ok(parsed) => {
                std::eprintln!(
                    "gpio parse: {:?}",
                    super::super::gp100_voltage::gpio_voltage(parsed).map(|_| ())
                );
                std::eprintln!(
                    "full tables parse: {:?}",
                    super::super::gp100_vbios_tables::Gp100Tables::from_rom(parsed).map(|_| ())
                );
            }
            Err(e) => std::eprintln!("BIT parse failed: {e:?}"),
        }
        for (name, bytes) in [
            ("volt-device-13.bin", volt_device_set(&rom).expect("device")),
            ("volt-rail-12.bin", volt_rail_set(&rom).expect("rail")),
            ("volt-policy-14.bin", volt_policy_set(&rom).expect("policy")),
        ] {
            let mut file = std::fs::File::create(std::path::Path::new(&out_dir).join(name))
                .expect("create output");
            file.write_all(&bytes).expect("write output");
        }
    }
}