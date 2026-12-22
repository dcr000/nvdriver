//! GP100's protected-memory (WPR) image for the high-secure ACR on the PMU: FECS and GPCCS only,
//! version-0 headers, written in place (no shadow copy).
//!
//! Layout and records follow Linux v6.8 Nouveau: `gm200_acr_wpr_layout`, `gm200_acr_wpr_build` and
//! `gm200_acr_wpr_patch` (`nvkm/subdev/acr/gm200.c`), `nvkm_acr_lsfw_load_bl_inst_data_sig`
//! (`nvkm/subdev/acr/lsfw.c`), `gm200_gr_acr_bld_write` (`nvkm/engine/gr/gm200.c`), and the structs
//! of `include/nvfw/{acr,flcn,fw}.h`. `gp106_wpr` and `gv11b_acr` build the later formats (SEC2,
//! 192-byte signatures, a shadow region), which this chip's ACR does not read.
//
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

use crate::le::{get, idx};

/// The region Nouveau reserves for these two falcons (`ALIGN(size, 0x40000)`); the ACR wants its
/// start and size on this boundary.
pub const REGION_BYTES: u32 = 0x4_0000;

/// `struct wpr_header`, `struct lsf_signature`, `struct lsb_header` and the packed
/// `struct flcn_bl_dmem_desc_v1`.
const WPR_HEADER_BYTES: u32 = 20;
const SIGNATURE_BYTES: u32 = 76;
const LSB_HEADER_BYTES: u32 = SIGNATURE_BYTES + 48;
const BL_DESC_BYTES: u32 = 76;
/// `11 /* MAX_LSF */` in `gm200_acr_wpr_layout`.
const MAX_LSF: u32 = 11;
/// `falcon_id` inside `struct lsf_signature`.
const SIGNATURE_FALCON_ID: usize = 72;

/// `enum nvkm_acr_lsf_id`.
const FALCON_PMU: u32 = 0;
const FALCON_FECS: u32 = 2;
const FALCON_GPCCS: u32 = 3;
/// `WPR_HEADER_V0_FALCON_ID_INVALID` ends the header list.
const FALCON_ID_INVALID: u32 = u32::MAX;
/// `WPR_HEADER_V0_STATUS_COPY`.
const STATUS_COPY: u32 = 1;
/// `NVKM_ACR_LSF_FORCE_PRIV_LOAD` (`gm200_gr_gpccs_acr.flags`).
const FORCE_PRIV_LOAD: u32 = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A firmware file is malformed or a signature does not belong to its falcon.
    Firmware,
    /// The address is not on a [`REGION_BYTES`] boundary, or the two images do not fit the region.
    Placement,
    /// The output is not [`REGION_BYTES`] long.
    Output,
}

/// The four linux-firmware files of one graphics falcon: `gr/<falcon>_{bl,inst,data,sig}.bin`.
#[derive(Clone, Copy)]
pub struct GraphicsFirmware<'a> {
    pub bootloader: &'a [u8],
    pub instructions: &'a [u8],
    pub data: &'a [u8],
    pub signature: &'a [u8],
}

/// One falcon's image as `nvkm_acr_lsfw_load_bl_inst_data_sig` sizes it: the bootloader, then code,
/// then data, each padded to 256 bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LsImage {
    /// Offset of the bootloader's code in its file.
    bootloader_source: usize,
    bootloader_size: u32,
    bootloader_imem_offset: u32,
    code_size: u32,
    data_size: u32,
}

/// Offsets of one falcon in the region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Placement {
    lsb: u32,
    image: u32,
    bld: u32,
}

const BLD_SIZE: u32 = BL_DESC_BYTES.next_multiple_of(256);

fn padded(value: u32) -> Result<u32, Error> {
    value.checked_next_multiple_of(256).ok_or(Error::Firmware)
}

fn padded_len(bytes: &[u8]) -> Result<u32, Error> {
    padded(u32::try_from(bytes.len()).map_err(|_| Error::Firmware)?)
}

/// `id` is the falcon the signature must name.
#[inline(never)]
fn inspect(input: &GraphicsFirmware<'_>, id: u32) -> Result<LsImage, Error> {
    if input.signature.len() != SIGNATURE_BYTES as usize
        || get::u32(input.signature, SIGNATURE_FALCON_ID) != Some(id)
        || input.instructions.is_empty()
        || input.data.is_empty()
    {
        return Err(Error::Firmware);
    }
    let word = |offset| get::u32(input.bootloader, offset).ok_or(Error::Firmware);
    // `struct nvfw_bin_hdr`: header_offset at 12, data_offset at 16; `struct nvfw_bl_desc`:
    // start_tag at 0, code_size at 12.
    let header = word(12)? as usize;
    let source = word(16)? as usize;
    let start_tag = word(header)?;
    let bootloader_size = padded(word(header.checked_add(12).ok_or(Error::Firmware)?)?)?;
    let end = source.checked_add(bootloader_size as usize);
    if bootloader_size == 0 || end.is_none_or(|end| end > input.bootloader.len()) {
        return Err(Error::Firmware);
    }
    Ok(LsImage {
        bootloader_source: source,
        bootloader_size,
        bootloader_imem_offset: start_tag.checked_mul(256).ok_or(Error::Firmware)?,
        code_size: padded_len(input.instructions)?,
        data_size: padded_len(input.data)?,
    })
}

/// `gm200_acr_wpr_layout` for FECS then GPCCS, the order `gm200_gr_load` adds them.
fn layout(images: [&LsImage; 2]) -> Result<[Placement; 2], Error> {
    let mut places = [Placement {
        lsb: 0,
        image: 0,
        bld: 0,
    }; 2];
    let mut end = MAX_LSF * WPR_HEADER_BYTES;
    for (place, image) in places.iter_mut().zip(images) {
        place.lsb = padded(end)?;
        place.image = (place.lsb + LSB_HEADER_BYTES).next_multiple_of(4096);
        // The sizes are multiples of 256, so the descriptor's alignment is already met.
        place.bld = [image.bootloader_size, image.code_size, image.data_size]
            .into_iter()
            .try_fold(place.image, u32::checked_add)
            .filter(|&bld| bld <= REGION_BYTES - BLD_SIZE)
            .ok_or(Error::Placement)?;
        end = place.bld + BLD_SIZE;
    }
    Ok(places)
}

/// Writes falcon number `index` of the header list. `output` is the zeroed region and `layout` has
/// placed every record inside it.
#[inline(never)]
fn write_falcon(
    input: &GraphicsFirmware<'_>,
    image: &LsImage,
    place: &Placement,
    (index, id): (usize, u32),
    wpr_address: u64,
    output: &mut [u8],
) {
    // `struct wpr_header`: falcon_id, lsb_offset, bootstrap_owner, lazy_bootstrap (no low-secure
    // RTOS runs on this chip's PMU here), status.
    let header = index * WPR_HEADER_BYTES as usize;
    for (field, value) in [id, place.lsb, FALCON_PMU, 0, STATUS_COPY]
        .into_iter()
        .enumerate()
    {
        idx::put_u32_opaque(output, header + field * 4, value);
    }
    // `struct lsb_header`: the signature file verbatim, then `struct lsb_header_tail`.
    let lsb = place.lsb as usize;
    idx::copy(&mut output[lsb..], input.signature);
    let app_data = image.bootloader_size + image.code_size;
    let flags = if id == FALCON_GPCCS {
        FORCE_PRIV_LOAD
    } else {
        0
    };
    for (field, value) in [
        place.image,                  // ucode_off
        app_data,                     // ucode_size
        image.data_size,              // data_size
        image.bootloader_size,        // bl_code_size
        image.bootloader_imem_offset, // bl_imem_off
        place.bld,                    // bl_data_off
        BLD_SIZE,                     // bl_data_size
        image.bootloader_size,        // app_code_off
        image.code_size,              // app_code_size
        app_data,                     // app_data_off
        image.data_size,              // app_data_size
        flags,                        // flags
    ]
    .into_iter()
    .enumerate()
    {
        idx::put_u32_opaque(output, lsb + SIGNATURE_BYTES as usize + field * 4, value);
    }
    let base = place.image as usize;
    let app_code = image.bootloader_size as usize;
    let source = image.bootloader_source;
    idx::copy(
        &mut output[base..],
        &input.bootloader[source..source + app_code],
    );
    idx::copy(&mut output[base + app_code..], input.instructions);
    idx::copy(&mut output[base + app_data as usize..], input.data);
    // `struct flcn_bl_dmem_desc_v1` of `gm200_gr_acr_bld_write`, with the WPR start that
    // `gm200_acr_wpr_patch` adds. Its other fields stay zero.
    let bld = place.bld as usize;
    let code = wpr_address + u64::from(place.image + image.bootloader_size);
    idx::put_u64(output, bld + 36, code); // code_dma_base
    idx::put_u32_opaque(output, bld + 48, image.code_size); // non_sec_code_size
    idx::put_u64(output, bld + 64, code + u64::from(image.code_size)); // data_dma_base
    idx::put_u32_opaque(output, bld + 72, image.data_size); // data_size
}

/// `gm200_acr_wpr_build` and `gm200_acr_wpr_patch`: fills the whole region for video memory address
/// `wpr_address`. The ACR checks the signatures.
#[inline(never)]
pub fn compose(
    fecs: &GraphicsFirmware<'_>,
    gpccs: &GraphicsFirmware<'_>,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<(), Error> {
    if !wpr_address.is_multiple_of(u64::from(REGION_BYTES))
        || wpr_address.checked_add(u64::from(REGION_BYTES)).is_none()
    {
        return Err(Error::Placement);
    }
    if output.len() != REGION_BYTES as usize {
        return Err(Error::Output);
    }
    let fecs_image = inspect(fecs, FALCON_FECS)?;
    let gpccs_image = inspect(gpccs, FALCON_GPCCS)?;
    let [fecs_place, gpccs_place] = layout([&fecs_image, &gpccs_image])?;
    idx::zero(output);
    write_falcon(
        fecs,
        &fecs_image,
        &fecs_place,
        (0, FALCON_FECS),
        wpr_address,
        output,
    );
    write_falcon(
        gpccs,
        &gpccs_image,
        &gpccs_place,
        (1, FALCON_GPCCS),
        wpr_address,
        output,
    );
    idx::put_u32(output, 2 * WPR_HEADER_BYTES as usize, FALCON_ID_INVALID);
    Ok(())
}

#[cfg(test)]
#[path = "gp100_wpr_tests.rs"]
mod tests;
