extern crate std;

use super::*;
use std::vec::Vec;

#[test]
fn every_reason_has_its_own_note_and_bit() {
    let notes: Vec<u32> = Fallback::ALL.iter().map(|r| r.note()).collect();
    assert_eq!(notes, [0x4c47_0303, 0x4c47_0304, 0x4c47_0305, 0x4c47_0306]);
    let mut bits = 0;
    for reason in Fallback::ALL {
        assert_eq!(bits & reason.bit(), 0, "{reason:?}");
        bits |= reason.bit();
    }
    // The reason numbers are the C log switch cases.
    let codes: Vec<u32> = Fallback::ALL.iter().map(|r| *r as u32).collect();
    assert_eq!(codes, [1, 2, 3, 4]);
}

#[test]
fn only_enoent_is_a_missing_firmware_fallback() {
    assert_eq!(
        Fallback::for_missing_firmware(true, -2),
        Some(Fallback::GrFirmwareMissing)
    );
    assert_eq!(
        Fallback::for_missing_firmware(false, -2),
        Some(Fallback::AcrFirmwareMissing)
    );
    for errno in [0, -1, -5, -12, -22, -27] {
        assert_eq!(Fallback::for_missing_firmware(true, errno), None);
        assert_eq!(Fallback::for_missing_firmware(false, errno), None);
    }
}

#[test]
fn firmware_list_is_linux_firmwares_gp100_set() {
    let expected = [
        "gr/sw_nonctx",
        "gr/sw_ctx",
        "gr/sw_bundle_init",
        "gr/sw_method_init",
        "gr/fecs_bl",
        "gr/fecs_inst",
        "gr/fecs_data",
        "gr/fecs_sig",
        "gr/gpccs_bl",
        "gr/gpccs_inst",
        "gr/gpccs_data",
        "gr/gpccs_sig",
        "acr/bl",
        "acr/ucode_load",
        "acr/ucode_unload",
    ];
    for (name, stem) in FIRMWARE.iter().zip(expected) {
        assert_eq!(*name, std::format!("nvidia/gp100/{stem}.bin\0").as_bytes());
    }
    assert_eq!(FIRMWARE_DIR, b"nvidia/gp100\0");
}

#[test]
fn survey_reports_the_first_missing_file_and_the_count() {
    // Everything present.
    let all = Survey::run(|_| 0);
    assert_eq!(
        all,
        Survey {
            first: None,
            missing: 0,
            bootloaders: 0
        }
    );
    assert_eq!(all.note_value(), 0);
    assert_eq!(all.first_name(), None);
    assert!(!all.directory_missing());
    assert_eq!(all.log_flags(), 0);

    // No directory at all.
    let none = Survey::run(|_| -2);
    assert!(none.directory_missing());
    assert_eq!(none.first_name(), Some(FIRMWARE[0]));
    assert_eq!(none.note_value(), 15 << 8 | 1);
    assert_eq!(none.bootloaders, 0b11);
    assert_eq!(none.log_flags(), 0b111);

    // Only the ACR load image missing.
    let acr = Survey::run(|name| {
        if name == b"nvidia/gp100/acr/ucode_load.bin\0" {
            -2
        } else {
            0
        }
    });
    assert_eq!(acr.first, Some(13));
    assert_eq!(acr.missing, 1);
    assert_eq!(acr.note_value(), 1 << 8 | 14);
    assert!(!acr.directory_missing());
    assert_eq!(acr.log_flags(), 0);

    // Errors other than ENOENT cannot tell, so they do not count as missing.
    let other = Survey::run(|_| -12);
    assert_eq!(
        other,
        Survey {
            first: None,
            missing: 0,
            bootloaders: 0
        }
    );
}

#[test]
fn survey_names_the_bootloaders_linked_into_gm200() {
    for (index, stem) in BOOTLOADERS.iter().zip(["fecs_bl", "gpccs_bl"]) {
        assert_eq!(
            FIRMWARE[*index],
            std::format!("nvidia/gp100/gr/{stem}.bin\0").as_bytes()
        );
    }
    // nvidia/gp100 installed without nvidia/gm200: both links dangle.
    let no_gm200 = Survey::run(|name| {
        if name.ends_with(b"_bl.bin\0") && name.starts_with(b"nvidia/gp100/gr/") {
            -2
        } else {
            0
        }
    });
    assert_eq!(no_gm200.missing, 2);
    assert_eq!(no_gm200.first, Some(4));
    assert_eq!(no_gm200.bootloaders, 0b11);
    assert_eq!(no_gm200.log_flags(), 0b110);
    let gpccs = Survey::run(|name| {
        if name == b"nvidia/gp100/gr/gpccs_bl.bin\0" {
            -2
        } else {
            0
        }
    });
    assert_eq!(gpccs.log_flags(), 0b100);
}

#[test]
fn a_gp100_legacy_start_never_reports_runtime_up() {
    assert_eq!(legacy_runtime_up_stage(false), 3);
    assert_ne!(legacy_runtime_up_stage(true), stage::RUNTIME_UP);
    // Its warning bit is outside every fallback reason's.
    for reason in Fallback::ALL {
        assert_eq!(reason.bit() & LEGACY_UP_BIT, 0, "{reason:?}");
        assert_ne!(reason as u32, LEGACY_UP_LOG_REASON);
    }
}
