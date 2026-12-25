use super::*;
use core::ptr;
use nv_rs_core::gpu::{
    firmware_pack::{MAGIC, VERSION},
    legacy_hal::chip::ChipId,
};

unsafe extern "C" {
    fn fixture_firmware_file_set(slot: u32, name: *const u8, data: *const u8, size: usize);
    safe fn fixture_firmware_held() -> u32;
    safe fn fixture_gp100_signed_gr_set(on: bool);
}

/// The firmware files of one test, under the names the driver asks for. The contents are made up;
/// only the structure is that of the real files.
pub(crate) struct Files {
    pack: Vec<u8>,
    bootloader: Vec<u8>,
    unload: Vec<u8>,
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// A container with these records, stored as they are.
fn pack(records: &[(u32, Vec<u8>)]) -> Vec<u8> {
    let count = records.len();
    let mut bytes = MAGIC.to_vec();
    bytes.extend(words(&[VERSION, count as u32]));
    bytes.extend([0; 32]);
    let mut at = (48 + 64 * count) as u32;
    for (descriptor, stored) in records {
        let size = stored.len() as u32;
        bytes.extend(words(&[*descriptor, 0, 0, size, size, 0, at, 0]));
        bytes.extend([0; 32]);
        at += size;
    }
    records.iter().for_each(|(_, stored)| bytes.extend(stored));
    bytes
}

/// `struct nvfw_hs_load_header`: code, data and one app of an image of 0x600 bytes or more.
const LOAD_HEADER: [u32; 9] = [0, 0x100, 0x200, 0x400, 1, 0x100, 0x100, 0, 0];

/// Every record a start needs. `register` is the only one of PGRAPH's register list.
fn records(register: u32) -> Vec<(u32, Vec<u8>)> {
    // The three images of the region with their layouts and signatures.
    let region = [
        0x114_92f0, 0x114_93f8, 0x114_86c0, 0x114_a478, 0x114_a568, 0x114_9878, 0x114_f6c8,
        0x114_f6b0, 0x114_b108,
    ];
    let mut records: Vec<_> = region.map(|descriptor| (descriptor, vec![0; 4])).into();
    let netlist = words(&[0, 1, REGION_NONCTX, 8, 20, register, 0]);
    records.push((wpr_blob::GP100_NETLIST, netlist));
    for (descriptor, size) in ACR_RECORDS {
        records.push((descriptor, vec![0; size]));
    }
    let mut set = |descriptor, bytes| {
        let record = records.iter_mut().find(|record| record.0 == descriptor);
        record.unwrap().1 = bytes;
    };
    set(ACR_RECORDS[1].0, words(&LOAD_HEADER));
    set(ACR_RECORDS[4].0, words(&[0x200]));
    records
}

/// `struct nvfw_bin_hdr`, then the header, then the image.
fn container(header: &[u32], image: usize) -> Vec<u8> {
    let image_at = 24 + 4 * header.len();
    let total = image_at + image;
    let mut bytes = words(&[0x10de, 1, total as u32, 24, image_at as u32, image as u32]);
    bytes.extend(words(header));
    bytes.resize(total, 0);
    bytes
}

const REGISTER: u32 = 0x40_4154;

impl Files {
    pub(crate) fn good() -> Self {
        // `struct nvfw_hs_header`: the debug and the production signature, the file offsets of the
        // patch location and of the signature index, the load header; then what they name.
        let mut unload = vec![56, 16, 72, 16, 88, 92, 96, 36];
        unload.extend([0; 8]);
        unload.extend([0x200, 0]);
        unload.extend(LOAD_HEADER);
        Self {
            pack: pack(&records(REGISTER)),
            bootloader: container(&[0xfd, 0, 0, 0x100, 0, 0], 0x100),
            unload: container(&unload, 0x600),
        }
    }

    pub(crate) fn without_unload_image() -> Self {
        Self { unload: Vec::new(), ..Self::good() }
    }

    /// Runs `test` with these files installed, an empty one missing, and with the parameter on.
    pub(crate) fn installed<T>(&self, test: impl FnOnce() -> T) -> T {
        let names = [
            c"nvidia-rs/580.178.04/gp100.fw",
            ACR_BOOTLOADER,
            ACR_UNLOAD,
        ];
        let files = [&self.pack, &self.bootloader, &self.unload];
        for (slot, (name, file)) in (0..).zip(names.into_iter().zip(files)) {
            let data = if file.is_empty() { ptr::null() } else { file.as_ptr() };
            // SAFETY: name and file outlive the test, which takes them out again.
            unsafe { fixture_firmware_file_set(slot, name.as_ptr().cast(), data, file.len()) };
        }
        let held = fixture_firmware_held();
        fixture_gp100_signed_gr_set(true);
        let result = test();
        fixture_gp100_signed_gr_set(false);
        for slot in 0..3 {
            // SAFETY: takes the file out.
            unsafe { fixture_firmware_file_set(slot, ptr::null(), ptr::null(), 0) };
        }
        assert_eq!(fixture_firmware_held(), held, "a file was not released");
        result
    }

    /// What [`collect`] says about them.
    fn failure(&self) -> Option<(Prepare, i32)> {
        self.installed(|| {
            let pci = ptr::null_mut();
            // SAFETY: the stubs of the loader, the notes and the log take any token.
            unsafe {
                let pack = LoadedPack::request_legacy(pci, ChipId::Gp100);
                collect(pci, pack.as_ref().ok()).err()
            }
        })
    }

    fn with_records(change: impl FnOnce(&mut Vec<(u32, Vec<u8>)>)) -> Self {
        let mut records = records(REGISTER);
        change(&mut records);
        Self { pack: pack(&records), ..Self::good() }
    }

    fn with_record(descriptor: u32, bytes: Vec<u8>) -> Self {
        Self::with_records(|records| {
            let record = records.iter_mut().find(|record| record.0 == descriptor);
            record.unwrap().1 = bytes;
        })
    }

    fn without_record(descriptor: u32) -> Self {
        Self::with_records(|records| records.retain(|record| record.0 != descriptor))
    }
}

#[test]
fn a_complete_set_of_files_is_accepted() {
    assert_eq!(Files::good().failure(), None);
}

#[test]
fn a_missing_file_is_named() {
    let good = Files::good;
    for (files, step) in [
        (Files { pack: Vec::new(), ..good() }, Prepare::Pack),
        (Files { bootloader: Vec::new(), ..good() }, Prepare::BootloaderFile),
        (Files::without_unload_image(), Prepare::UnloadFile),
    ] {
        assert_eq!(files.failure(), Some((step, -2)));
    }
}

#[test]
fn a_file_of_another_version_or_a_damaged_one_is_refused() {
    let good = Files::good;
    let cut = |mut file: Vec<u8>| {
        file.truncate(file.len() - 4);
        file
    };
    let gpccs_image = 0x114_a478;
    for (files, failed) in [
        // An older extractor wrote no graphics records.
        (Files::without_record(gpccs_image), (Prepare::Pack, -22)),
        (Files::without_record(ACR_RECORDS[0].0), (Prepare::AcrRecords, -2)),
        (
            Files::with_record(ACR_RECORDS[0].0, vec![0; 0x2f00]),
            (Prepare::AcrRecords, -22),
        ),
        // More than one app.
        (
            Files::with_record(ACR_RECORDS[1].0, words(&[0, 0x100, 0x200, 0x400, 2, 0x100, 0x100, 0, 0])),
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files::with_record(wpr_blob::GP100_NETLIST, vec![0; NETLIST_BYTES + 4]),
            (Prepare::Netlist, -22),
        ),
        // No register list, and one that names a register of the PMU.
        (
            Files::with_record(wpr_blob::GP100_NETLIST, words(&[0, 0])),
            (Prepare::NonContextList, -22),
        ),
        (
            Files { pack: pack(&records(0x10_a100)), ..good() },
            (Prepare::NonContextList, -22),
        ),
        (
            Files { bootloader: cut(good().bootloader), ..good() },
            (Prepare::LoadFirmware, -22),
        ),
        (
            Files { unload: cut(good().unload), ..good() },
            (Prepare::UnloadFirmware, -22),
        ),
    ] {
        assert_eq!(files.failure(), Some(failed));
    }
}

#[test]
fn only_the_board_that_ran_it_starts_with_it() {
    let boards = [0x15f7, 0x15f8, 0x15f9].map(|device| board_tested(ptr::null_mut(), device));
    assert_eq!(boards, [false, true, false]);
}
