// SPDX-License-Identifier: MIT
//
// GM200-style (GP100) protected-memory image: FECS and GPCCS only, version-0 headers, written in
// place (no shadow copy), bootstrapped by the HS ACR running on the PMU.
//
// Layout and record references (Linux v6.8 Nouveau):
// - nvkm/subdev/acr/gm200.c: gm200_acr_wpr_layout, gm200_acr_wpr_build, gm200_acr_wpr_build_lsb,
//   gm200_acr_wpr_build_lsb_tail, gm200_acr_wpr_alloc (ALIGN(size, 0x40000)), gm200_acr_wpr_patch
//   (boot descriptor DMA bases + WPR start).
// - nvkm/subdev/acr/lsfw.c: nvkm_acr_lsfw_load_bl_inst_data_sig (image and size fields).
// - nvkm/engine/gr/gm200.c: gm200_gr_acr_bld_write, gm200_gr_fecs_acr / gm200_gr_gpccs_acr
//   (GPCCS carries NVKM_ACR_LSF_FORCE_PRIV_LOAD).
// - include/nvfw/acr.h: struct wpr_header (20 bytes), struct lsf_signature (76 bytes),
//   struct lsb_header_tail (48 bytes), struct lsb_header (124 bytes).
// - include/nvfw/flcn.h: struct flcn_bl_dmem_desc_v1 (packed, 76 bytes).
// - include/nvfw/fw.h: struct nvfw_bin_hdr, struct nvfw_bl_desc.
// Copyright 2019 Red Hat Inc.
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included
// in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
// OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
// ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
// OTHER DEALINGS IN THE SOFTWARE.

use super::gp107_wpr::GraphicsFirmware;

/// sizeof(struct wpr_header).
pub const WPR_HEADER_BYTES: u32 = 20;
/// sizeof(struct lsf_signature).
pub const LSF_SIGNATURE_BYTES: u32 = 76;
/// sizeof(struct lsb_header_tail).
pub const LSB_TAIL_BYTES: u32 = 48;
/// sizeof(struct lsb_header).
pub const LSB_HEADER_BYTES: u32 = LSF_SIGNATURE_BYTES + LSB_TAIL_BYTES;
/// sizeof(struct flcn_bl_dmem_desc_v1) (packed).
pub const BL_DESC_BYTES: u32 = 76;
/// `11 /* MAX_LSF */` in gm200_acr_wpr_layout.
pub const MAX_LSF: u32 = 11;
/// gm200_acr_wpr_alloc: ALIGN(wpr_size, 0x40000).
pub const WPR_ALIGNMENT: u32 = 0x4_0000;
/// enum nvkm_acr_lsf_id.
pub const FALCON_PMU: u32 = 0;
pub const FALCON_FECS: u32 = 2;
pub const FALCON_GPCCS: u32 = 3;
/// WPR_HEADER_V0_FALCON_ID_INVALID.
pub const FALCON_ID_INVALID: u32 = 0xffff_ffff;
/// WPR_HEADER_V0_STATUS_COPY.
pub const STATUS_COPY: u32 = 1;
/// NVKM_ACR_LSF_FORCE_PRIV_LOAD (gm200_gr_gpccs_acr.flags).
pub const LSF_FORCE_PRIV_LOAD: u32 = 0x8;
/// FALCON_DMAIDX_UCODE (gm200_gr_acr_bld_write ctx_dma).
pub const DMAIDX_UCODE: u32 = 0;

/// Offsets of the lsb_header_tail fields inside an LSB header.
pub mod tail {
    use super::LSF_SIGNATURE_BYTES;
    const T: usize = LSF_SIGNATURE_BYTES as usize;
    pub const UCODE_OFF: usize = T;
    pub const UCODE_SIZE: usize = T + 4;
    pub const DATA_SIZE: usize = T + 8;
    pub const BL_CODE_SIZE: usize = T + 12;
    pub const BL_IMEM_OFF: usize = T + 16;
    pub const BL_DATA_OFF: usize = T + 20;
    pub const BL_DATA_SIZE: usize = T + 24;
    pub const APP_CODE_OFF: usize = T + 28;
    pub const APP_CODE_SIZE: usize = T + 32;
    pub const APP_DATA_OFF: usize = T + 36;
    pub const APP_DATA_SIZE: usize = T + 40;
    pub const FLAGS: usize = T + 44;
}

/// Offsets inside struct flcn_bl_dmem_desc_v1 (packed).
pub mod bl_desc {
    pub const CTX_DMA: usize = 32;
    pub const CODE_DMA_BASE: usize = 36;
    pub const NON_SEC_CODE_OFF: usize = 44;
    pub const NON_SEC_CODE_SIZE: usize = 48;
    pub const SEC_CODE_OFF: usize = 52;
    pub const SEC_CODE_SIZE: usize = 56;
    pub const CODE_ENTRY_POINT: usize = 60;
    pub const DATA_DMA_BASE: usize = 64;
    pub const DATA_SIZE: usize = 72;
}

/// Offset of `falcon_id` inside struct lsf_signature.
pub const SIGNATURE_FALCON_ID: usize = 72;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A firmware file is malformed or a signature does not belong to its falcon.
    Firmware,
    /// The WPR address is not 0x40000-aligned or the layout overflows.
    Placement,
    /// The output buffer is smaller than the aligned region.
    Output,
}

/// One LS falcon image as nvkm_acr_lsfw_load_bl_inst_data_sig sizes it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LsImage {
    pub bootloader_size: u32,
    pub bootloader_imem_offset: u32,
    /// app_start_offset (= bootloader_size); app_resident_code_offset is 0.
    pub app_start: u32,
    pub code_size: u32,
    /// app_resident_data_offset (= code_size).
    pub data_offset: u32,
    pub data_size: u32,
    /// img.size = bootloader_size + app_size.
    pub image_size: u32,
    /// ucode_size = ALIGN(app_resident_data_offset, 256) + bootloader_size.
    pub ucode_size: u32,
    /// data_size field of the LSB tail = app_size + bootloader_size - ucode_size.
    pub lsb_data_size: u32,
    /// Byte offset of the boot loader code inside the bl file.
    bootloader_source: usize,
}

/// Offsets one falcon gets in the WPR (gm200_acr_wpr_layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placement {
    pub lsb: u32,
    pub image: u32,
    pub bld: u32,
    /// bl_data_size = ALIGN(sizeof(flcn_bl_dmem_desc_v1), 256).
    pub bld_size: u32,
}

fn align(value: u32, alignment: u32) -> Result<u32, Error> {
    Ok(value.checked_add(alignment - 1).ok_or(Error::Placement)? & !(alignment - 1))
}

fn word(input: &[u8], offset: usize) -> Result<u32, Error> {
    let bytes = input
        .get(offset..offset.checked_add(4).ok_or(Error::Firmware)?)
        .ok_or(Error::Firmware)?;
    Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

fn put(output: &mut [u8], offset: usize, value: u32) -> Result<(), Error> {
    let slot = output
        .get_mut(offset..offset.checked_add(4).ok_or(Error::Output)?)
        .ok_or(Error::Output)?;
    for (byte, source) in slot.iter_mut().zip(value.to_le_bytes()) {
        *byte = core::hint::black_box(source);
    }
    Ok(())
}

fn put64(output: &mut [u8], offset: usize, value: u64) -> Result<(), Error> {
    put(output, offset, value as u32)?;
    put(output, offset + 4, (value >> 32) as u32)
}

fn copy(output: &mut [u8], offset: usize, source: &[u8]) -> Result<(), Error> {
    let slot = output
        .get_mut(offset..offset.checked_add(source.len()).ok_or(Error::Output)?)
        .ok_or(Error::Output)?;
    for (byte, value) in slot.iter_mut().zip(source.iter()) {
        *byte = core::hint::black_box(*value);
    }
    Ok(())
}

/// nvkm_acr_lsfw_load_bl_inst_data_sig for one falcon. `id` is the expected falcon of the
/// signature (struct lsf_signature.falcon_id); the signature must be exactly 76 bytes
/// (gm200_acr_wpr_build_lsb WARN_ONs and fails otherwise).
#[inline(never)]
pub fn inspect(input: GraphicsFirmware<'_>, id: u32) -> Result<LsImage, Error> {
    if input.signature.len() != LSF_SIGNATURE_BYTES as usize
        || word(input.signature, SIGNATURE_FALCON_ID)? != id
        || input.instructions.is_empty()
        || input.data.is_empty()
    {
        return Err(Error::Firmware);
    }
    // struct nvfw_bin_hdr: header_offset at 12, data_offset at 16.
    let header = word(input.bootloader, 12)? as usize;
    let data = word(input.bootloader, 16)? as usize;
    // struct nvfw_bl_desc: start_tag at 0, code_size at 12.
    let start_tag = word(input.bootloader, header)?;
    let code_size = word(
        input.bootloader,
        header.checked_add(12).ok_or(Error::Firmware)?,
    )?;
    let bootloader_size = align(code_size, 256)?;
    // memcpy(img.data, bldata, bootloader_size): the bytes must exist in the file.
    if bootloader_size == 0
        || data
            .checked_add(bootloader_size as usize)
            .ok_or(Error::Firmware)?
            > input.bootloader.len()
    {
        return Err(Error::Firmware);
    }
    let code = align(
        u32::try_from(input.instructions.len()).map_err(|_| Error::Firmware)?,
        256,
    )?;
    let data_size = align(
        u32::try_from(input.data.len()).map_err(|_| Error::Firmware)?,
        256,
    )?;
    let app_size = code.checked_add(data_size).ok_or(Error::Firmware)?;
    let image_size = bootloader_size
        .checked_add(app_size)
        .ok_or(Error::Firmware)?;
    let ucode_size = align(code, 256)?
        .checked_add(bootloader_size)
        .ok_or(Error::Firmware)?;
    Ok(LsImage {
        bootloader_size,
        bootloader_imem_offset: start_tag.checked_mul(256).ok_or(Error::Firmware)?,
        app_start: bootloader_size,
        code_size: code,
        data_offset: code,
        data_size,
        image_size,
        ucode_size,
        lsb_data_size: image_size - ucode_size,
        bootloader_source: data,
    })
}

/// gm200_acr_wpr_layout for FECS then GPCCS (the order gm200_gr_load adds them).
/// Returns both placements and the unaligned WPR size.
pub fn layout(fecs: &LsImage, gpccs: &LsImage) -> Result<([Placement; 2], u32), Error> {
    let mut wpr = MAX_LSF * WPR_HEADER_BYTES;
    let mut out = [Placement {
        lsb: 0,
        image: 0,
        bld: 0,
        bld_size: 0,
    }; 2];
    for (slot, image) in out.iter_mut().zip([fecs, gpccs]) {
        wpr = align(wpr, 256)?;
        slot.lsb = wpr;
        wpr = wpr.checked_add(LSB_HEADER_BYTES).ok_or(Error::Placement)?;
        wpr = align(wpr, 4096)?;
        slot.image = wpr;
        wpr = wpr.checked_add(image.image_size).ok_or(Error::Placement)?;
        wpr = align(wpr, 256)?;
        slot.bld = wpr;
        slot.bld_size = align(BL_DESC_BYTES, 256)?;
        wpr = wpr.checked_add(slot.bld_size).ok_or(Error::Placement)?;
    }
    Ok((out, wpr))
}

/// Size of the protected region gm200_acr_wpr_alloc reserves for these two falcons.
pub fn region_bytes(fecs: GraphicsFirmware<'_>, gpccs: GraphicsFirmware<'_>) -> Result<u32, Error> {
    let fecs = inspect(fecs, FALCON_FECS)?;
    let gpccs = inspect(gpccs, FALCON_GPCCS)?;
    align(layout(&fecs, &gpccs)?.1, WPR_ALIGNMENT)
}

#[inline(never)]
fn write_falcon(
    input: GraphicsFirmware<'_>,
    image: &LsImage,
    place: &Placement,
    id: u32,
    index: usize,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<(), Error> {
    // struct wpr_header: falcon_id, lsb_offset, bootstrap_owner = PMU, lazy_bootstrap = 0
    // (no LS RTOS on this chip), status = COPY.
    let header = index * WPR_HEADER_BYTES as usize;
    for (field, value) in [id, place.lsb, FALCON_PMU, 0, STATUS_COPY]
        .into_iter()
        .enumerate()
    {
        put(output, header + field * 4, value)?;
    }
    // struct lsb_header: the signature file verbatim, then the tail.
    let lsb = place.lsb as usize;
    copy(output, lsb, input.signature)?;
    let flags = if id == FALCON_GPCCS {
        LSF_FORCE_PRIV_LOAD
    } else {
        0
    };
    for (offset, value) in [
        (tail::UCODE_OFF, place.image),
        (tail::UCODE_SIZE, image.ucode_size),
        (tail::DATA_SIZE, image.lsb_data_size),
        (tail::BL_CODE_SIZE, image.bootloader_size),
        (tail::BL_IMEM_OFF, image.bootloader_imem_offset),
        (tail::BL_DATA_OFF, place.bld),
        (tail::BL_DATA_SIZE, place.bld_size),
        (tail::APP_CODE_OFF, image.app_start),
        (tail::APP_CODE_SIZE, image.code_size),
        (tail::APP_DATA_OFF, image.app_start + image.data_offset),
        (tail::APP_DATA_SIZE, image.data_size),
        (tail::FLAGS, flags),
    ] {
        put(output, lsb + offset, value)?;
    }
    // The image: boot loader, then inst at app_start, then data at app_start + data_offset.
    let base = place.image as usize;
    let source = image.bootloader_source;
    copy(
        output,
        base,
        &input.bootloader[source..source + image.bootloader_size as usize],
    )?;
    copy(output, base + image.app_start as usize, input.instructions)?;
    copy(
        output,
        base + (image.app_start + image.data_offset) as usize,
        input.data,
    )?;
    // gm200_gr_acr_bld_write, then gm200_acr_wpr_patch adds the WPR start (wpr_prev = 0).
    let code = wpr_address + u64::from(place.image) + u64::from(image.app_start);
    let data = code + u64::from(image.data_offset);
    let bld = place.bld as usize;
    put(output, bld + bl_desc::CTX_DMA, DMAIDX_UCODE)?;
    put64(output, bld + bl_desc::CODE_DMA_BASE, code)?;
    put(output, bld + bl_desc::NON_SEC_CODE_OFF, 0)?;
    put(output, bld + bl_desc::NON_SEC_CODE_SIZE, image.code_size)?;
    put(output, bld + bl_desc::SEC_CODE_OFF, 0)?;
    put(output, bld + bl_desc::SEC_CODE_SIZE, 0)?;
    put(output, bld + bl_desc::CODE_ENTRY_POINT, 0)?;
    put64(output, bld + bl_desc::DATA_DMA_BASE, data)?;
    put(output, bld + bl_desc::DATA_SIZE, image.data_size)
}

/// gm200_acr_wpr_build + gm200_acr_wpr_patch for FECS and GPCCS at `wpr_address`. Zeroes and fills
/// the whole aligned region and returns its size. Signature verification belongs to the ACR.
#[inline(never)]
pub fn compose(
    fecs: GraphicsFirmware<'_>,
    gpccs: GraphicsFirmware<'_>,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    if wpr_address & u64::from(WPR_ALIGNMENT - 1) != 0 {
        return Err(Error::Placement);
    }
    let fecs_image = inspect(fecs, FALCON_FECS)?;
    let gpccs_image = inspect(gpccs, FALCON_GPCCS)?;
    let (places, size) = layout(&fecs_image, &gpccs_image)?;
    let region = align(size, WPR_ALIGNMENT)?;
    wpr_address
        .checked_add(u64::from(region))
        .ok_or(Error::Placement)?;
    let output = output.get_mut(..region as usize).ok_or(Error::Output)?;
    for byte in output.iter_mut() {
        *byte = core::hint::black_box(0);
    }
    write_falcon(
        fecs,
        &fecs_image,
        &places[0],
        FALCON_FECS,
        0,
        wpr_address,
        output,
    )?;
    write_falcon(
        gpccs,
        &gpccs_image,
        &places[1],
        FALCON_GPCCS,
        1,
        wpr_address,
        output,
    )?;
    // Finalise WPR: nvkm_wo32(acr->wpr, offset, WPR_HEADER_V0_FALCON_ID_INVALID).
    put(output, 2 * WPR_HEADER_BYTES as usize, FALCON_ID_INVALID)?;
    Ok(region)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;
    use std::vec::Vec;

    /// A bl file: nvfw_bin_hdr (header at 0x18, data at 0x40), nvfw_bl_desc, code bytes.
    fn bootloader(start_tag: u32, code_size: u32) -> Vec<u8> {
        let mut file = vec![0u8; 0x40 + 0x200];
        for (offset, value) in [
            (0usize, 0x10de),
            (4, 1),
            (8, 0x240),
            (12, 0x18),
            (16, 0x40),
            (20, 0x200),
        ] {
            file[offset..offset + 4].copy_from_slice(&(value as u32).to_le_bytes());
        }
        file[0x18..0x1c].copy_from_slice(&start_tag.to_le_bytes());
        file[0x24..0x28].copy_from_slice(&code_size.to_le_bytes());
        for (index, byte) in file[0x40..].iter_mut().enumerate() {
            *byte = (index as u8) | 1;
        }
        file
    }

    fn signature(id: u32) -> Vec<u8> {
        let mut sig = vec![0x5au8; 76];
        sig[72..76].copy_from_slice(&id.to_le_bytes());
        sig
    }

    fn get(bytes: &[u8], offset: usize) -> u32 {
        u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
    }

    #[test]
    fn struct_sizes_match_nvfw_headers() {
        // struct wpr_header: 5 x u32; struct lsf_signature: 2x16 + 2x16 + 3 x u32;
        // struct lsb_header_tail: 12 x u32; flcn_bl_dmem_desc_v1 packed:
        // 4+4 u32, u32, u64, 5 x u32, u64, u32.
        assert_eq!(WPR_HEADER_BYTES, 5 * 4);
        assert_eq!(LSF_SIGNATURE_BYTES, 32 + 32 + 12);
        assert_eq!(LSB_TAIL_BYTES, 12 * 4);
        assert_eq!(LSB_HEADER_BYTES, 124);
        assert_eq!(BL_DESC_BYTES, 16 + 16 + 4 + 8 + 5 * 4 + 8 + 4);
        assert_eq!(bl_desc::DATA_SIZE + 4, BL_DESC_BYTES as usize);
        assert_eq!(tail::FLAGS + 4, LSB_HEADER_BYTES as usize);
    }

    #[test]
    fn layout_follows_gm200_acr_wpr_layout() {
        let fecs_bl = bootloader(0xfd, 0x1f0);
        let gpccs_bl = bootloader(0x34, 0x100);
        let (fecs_inst, fecs_data) = (vec![1u8; 0x51ab], vec![2u8; 0x7ec]);
        let (gpccs_inst, gpccs_data) = (vec![3u8; 0x30aa], vec![4u8; 0x820]);
        let (fecs_sig, gpccs_sig) = (signature(2), signature(3));
        let fecs = GraphicsFirmware {
            bootloader: &fecs_bl,
            instructions: &fecs_inst,
            data: &fecs_data,
            signature: &fecs_sig,
        };
        let gpccs = GraphicsFirmware {
            bootloader: &gpccs_bl,
            instructions: &gpccs_inst,
            data: &gpccs_data,
            signature: &gpccs_sig,
        };
        let f = inspect(fecs, FALCON_FECS).unwrap();
        assert_eq!(f.bootloader_size, 0x200);
        assert_eq!(f.bootloader_imem_offset, 0xfd00);
        assert_eq!(
            (f.code_size, f.data_offset, f.data_size),
            (0x5200, 0x5200, 0x800)
        );
        assert_eq!(f.image_size, 0x200 + 0x5a00);
        assert_eq!(f.ucode_size, 0x5200 + 0x200);
        assert_eq!(f.lsb_data_size, 0x800);
        let g = inspect(gpccs, FALCON_GPCCS).unwrap();
        let (places, size) = layout(&f, &g).unwrap();
        // 11 * 20 = 220 -> ALIGN 256 = 0x100; + 124 -> ALIGN 4096 = 0x1000.
        assert_eq!(
            places[0],
            Placement {
                lsb: 0x100,
                image: 0x1000,
                bld: 0x6c00,
                bld_size: 0x100
            }
        );
        // 0x6d00 + 124 -> ALIGN 4096 = 0x7000; image 0x100 + 0x3100 + 0x900.
        assert_eq!(places[1].lsb, 0x6d00);
        assert_eq!(places[1].image, 0x7000);
        assert_eq!(places[1].bld, 0x7000 + 0x100 + 0x3100 + 0x900);
        assert_eq!(size, places[1].bld + 0x100);

        let wpr = 0x3_f800_0000u64;
        let mut out = vec![0xeeu8; 0x40000];
        assert_eq!(compose(fecs, gpccs, wpr, &mut out), Ok(0x40000));
        // WPR headers.
        assert_eq!(
            [0, 4, 8, 12, 16].map(|o| get(&out, o)),
            [FALCON_FECS, 0x100, FALCON_PMU, 0, STATUS_COPY]
        );
        assert_eq!(
            [20, 24, 28, 32, 36].map(|o| get(&out, o)),
            [FALCON_GPCCS, 0x6d00, FALCON_PMU, 0, STATUS_COPY]
        );
        assert_eq!(get(&out, 40), FALCON_ID_INVALID);
        assert_eq!(get(&out, 44), 0);
        // FECS LSB header.
        assert_eq!(&out[0x100..0x100 + 76], &fecs_sig[..]);
        let t = |o| get(&out, 0x100 + o);
        assert_eq!(t(tail::UCODE_OFF), 0x1000);
        assert_eq!(t(tail::UCODE_SIZE), 0x5400);
        assert_eq!(t(tail::DATA_SIZE), 0x800);
        assert_eq!(t(tail::BL_CODE_SIZE), 0x200);
        assert_eq!(t(tail::BL_IMEM_OFF), 0xfd00);
        assert_eq!(t(tail::BL_DATA_OFF), 0x6c00);
        assert_eq!(t(tail::BL_DATA_SIZE), 0x100);
        assert_eq!(t(tail::APP_CODE_OFF), 0x200);
        assert_eq!(t(tail::APP_CODE_SIZE), 0x5200);
        assert_eq!(t(tail::APP_DATA_OFF), 0x5400);
        assert_eq!(t(tail::APP_DATA_SIZE), 0x800);
        assert_eq!(t(tail::FLAGS), 0);
        assert_eq!(get(&out, 0x6d00 + tail::FLAGS), LSF_FORCE_PRIV_LOAD);
        // FECS image.
        assert_eq!(&out[0x1000..0x1200], &fecs_bl[0x40..0x240]);
        assert_eq!(&out[0x1200..0x1200 + 0x51ab], &fecs_inst[..]);
        assert_eq!(out[0x1200 + 0x51ab], 0);
        assert_eq!(&out[0x6400..0x6400 + 0x7ec], &fecs_data[..]);
        // FECS boot descriptor: absolute DMA bases.
        let d = |o| get(&out, 0x6c00 + o);
        assert_eq!(d(bl_desc::CTX_DMA), DMAIDX_UCODE);
        assert_eq!(d(bl_desc::CODE_DMA_BASE), (wpr + 0x1200) as u32);
        assert_eq!(d(bl_desc::CODE_DMA_BASE + 4), (wpr >> 32) as u32);
        assert_eq!(d(bl_desc::NON_SEC_CODE_SIZE), 0x5200);
        assert_eq!(d(bl_desc::DATA_DMA_BASE), (wpr + 0x6400) as u32);
        assert_eq!(d(bl_desc::DATA_DMA_BASE + 4), (wpr >> 32) as u32);
        assert_eq!(d(bl_desc::DATA_SIZE), 0x800);
        assert!(out[0x6c00 + 76..0x6d00].iter().all(|&b| b == 0));
        // The region past the layout is zero.
        assert!(out[size as usize..].iter().all(|&b| b == 0));
    }

    #[test]
    fn rejects_foreign_signature_and_misaligned_wpr() {
        let bl = bootloader(0, 0x100);
        let (inst, data, sig) = (vec![1u8; 0x100], vec![2u8; 0x100], signature(3));
        let fw = GraphicsFirmware {
            bootloader: &bl,
            instructions: &inst,
            data: &data,
            signature: &sig,
        };
        assert_eq!(inspect(fw, FALCON_FECS), Err(Error::Firmware));
        let short = vec![0u8; 192];
        let v1 = GraphicsFirmware {
            signature: &short,
            ..fw
        };
        assert_eq!(inspect(v1, FALCON_GPCCS), Err(Error::Firmware));
        let mut out = vec![0u8; 0x40000];
        assert_eq!(compose(fw, fw, 0x1000, &mut out), Err(Error::Placement));
    }
}
