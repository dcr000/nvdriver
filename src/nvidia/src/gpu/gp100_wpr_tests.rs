extern crate std;
use super::*;
use crate::le;
use std::{vec, vec::Vec};

/// A `*_bl.bin`: `nvfw_bin_hdr` (header at 0x18, data at 0x40), `nvfw_bl_desc`, code.
fn bootloader(start_tag: u32, code_size: u32) -> Vec<u8> {
    let mut file = vec![0u8; 0x40 + 0x200];
    for (offset, value) in [
        (0, 0x10de),
        (4, 1),
        (8, 0x240),
        (12, 0x18),
        (16, 0x40),
        (20, 0x200),
        (0x18, start_tag),
        (0x24, code_size),
    ] {
        le::set::u32(&mut file, offset, value);
    }
    for (index, byte) in file[0x40..].iter_mut().enumerate() {
        *byte = index as u8 | 1;
    }
    file
}

fn signature(id: u32) -> Vec<u8> {
    let mut signature = vec![0x5au8; 76];
    le::set::u32(&mut signature, 72, id);
    signature
}

/// The four files of a FECS or GPCCS with sizes close to the real ones.
struct Files([Vec<u8>; 4]);

impl Files {
    fn fecs() -> Self {
        Self([
            bootloader(0xfd, 0x1f0),
            vec![1; 0x51ab],
            vec![2; 0x7ec],
            signature(FALCON_FECS),
        ])
    }

    fn gpccs() -> Self {
        Self([
            bootloader(0x34, 0x100),
            vec![3; 0x30aa],
            vec![4; 0x820],
            signature(FALCON_GPCCS),
        ])
    }

    fn firmware(&self) -> GraphicsFirmware<'_> {
        let [bootloader, instructions, data, signature] = &self.0;
        GraphicsFirmware {
            bootloader,
            instructions,
            data,
            signature,
        }
    }
}

#[test]
fn images_are_sized_and_placed_like_nouveau() {
    let (fecs, gpccs) = (Files::fecs(), Files::gpccs());
    let fecs = inspect(&fecs.firmware(), FALCON_FECS).unwrap();
    let gpccs = inspect(&gpccs.firmware(), FALCON_GPCCS).unwrap();
    assert_eq!(
        fecs,
        LsImage {
            bootloader_source: 0x40,
            bootloader_size: 0x200,
            bootloader_imem_offset: 0xfd00,
            code_size: 0x5200,
            data_size: 0x800,
        }
    );
    // 11 * 20 = 220 aligned to 0x100; + 124 aligned to 0x1000. The second record starts behind the
    // first descriptor: 0x6d00 + 124 aligned to 0x7000.
    assert_eq!(
        layout([&fecs, &gpccs]).unwrap(),
        [
            Placement {
                lsb: 0x100,
                image: 0x1000,
                bld: 0x6c00,
            },
            Placement {
                lsb: 0x6d00,
                image: 0x7000,
                bld: 0x7000 + 0x100 + 0x3100 + 0x900,
            },
        ]
    );
}

#[test]
fn compose_writes_headers_images_and_boot_descriptors() {
    let (fecs, gpccs) = (Files::fecs(), Files::gpccs());
    let wpr = 0x3_f800_0000u64;
    let mut out = vec![0xeeu8; REGION_BYTES as usize];
    assert_eq!(
        compose(&fecs.firmware(), &gpccs.firmware(), wpr, &mut out),
        Ok(())
    );
    let words = |offset: usize, count: usize| -> Vec<u32> {
        (0..count)
            .map(|word| le::u32(&out, offset + word * 4))
            .collect()
    };
    assert_eq!(words(0, 5), [2, 0x100, 0, 0, 1]);
    assert_eq!(words(20, 5), [3, 0x6d00, 0, 0, 1]);
    assert_eq!(words(40, 2), [FALCON_ID_INVALID, 0]);

    assert_eq!(out[0x100..0x100 + 76], fecs.0[3]);
    assert_eq!(
        words(0x100 + 76, 12),
        [0x1000, 0x5400, 0x800, 0x200, 0xfd00, 0x6c00, 0x100, 0x200, 0x5200, 0x5400, 0x800, 0]
    );
    // The last word of GPCCS's header: FORCE_PRIV_LOAD.
    assert_eq!(words(0x6d00 + 76 + 44, 1), [8]);

    assert_eq!(out[0x1000..0x1200], fecs.0[0][0x40..0x240]);
    assert_eq!(out[0x1200..0x1200 + 0x51ab], fecs.0[1]);
    assert_eq!(out[0x1200 + 0x51ab], 0);
    assert_eq!(out[0x6400..0x6400 + 0x7ec], fecs.0[2]);

    // FECS's boot descriptor holds absolute addresses.
    let mut descriptor = [0u32; 19];
    descriptor[9] = 0xf800_1200;
    descriptor[10] = 3;
    descriptor[12] = 0x5200;
    descriptor[16] = 0xf800_6400;
    descriptor[17] = 3;
    descriptor[18] = 0x800;
    assert_eq!(words(0x6c00, 19), descriptor);
    assert!(out[0x6c00 + 76..0x6d00].iter().all(|&byte| byte == 0));
    assert!(out[0xac00..].iter().all(|&byte| byte == 0));
}

#[test]
fn malformed_firmware_is_refused() {
    let good = Files::fecs();
    let check = |change: fn(&mut Files)| {
        let mut files = Files::fecs();
        change(&mut files);
        inspect(&files.firmware(), FALCON_FECS)
    };
    assert!(inspect(&good.firmware(), FALCON_FECS).is_ok());
    // Another falcon's signature, and the later format's 192-byte one.
    assert_eq!(
        inspect(&good.firmware(), FALCON_GPCCS),
        Err(Error::Firmware)
    );
    assert_eq!(check(|f| f.0[3].resize(192, 0)), Err(Error::Firmware));
    assert_eq!(check(|f| f.0[1].clear()), Err(Error::Firmware));
    assert_eq!(check(|f| f.0[2].clear()), Err(Error::Firmware));
    assert_eq!(check(|f| f.0[0].truncate(16)), Err(Error::Firmware));
    for (offset, value) in [(12, u32::MAX), (16, u32::MAX), (0x24, 0), (0x24, 0x201)] {
        let mut files = Files::fecs();
        le::set::u32(&mut files.0[0], offset, value);
        let result = inspect(&files.firmware(), FALCON_FECS);
        assert_eq!(result, Err(Error::Firmware), "{offset:#x} = {value:#x}");
    }
}

#[test]
fn compose_refuses_a_bad_region() {
    let (mut fecs, gpccs) = (Files::fecs(), Files::gpccs());
    let mut out = vec![0u8; REGION_BYTES as usize];
    let run = |fecs: &Files, address, out: &mut [u8]| {
        compose(&fecs.firmware(), &gpccs.firmware(), address, out)
    };
    assert_eq!(run(&fecs, 0x1000, &mut out), Err(Error::Placement));
    let last = u64::MAX - 0x3_ffff;
    assert_eq!(run(&fecs, last, &mut out), Err(Error::Placement));
    let short = &mut out[..0x2_0000];
    assert_eq!(run(&fecs, 0x4_0000, short), Err(Error::Output));
    // FECS fits, GPCCS behind it does not.
    fecs.0[1].resize(0x3_c000, 1);
    assert_eq!(run(&fecs, 0x4_0000, &mut out), Err(Error::Placement));
}
