// SPDX-License-Identifier: MIT
//! Decode the GP107 HS ACR firmware format and prepare a local load image.
//! Format references: Linux v6.8 Nouveau include/nvfw/{acr,fw,hs}.h,
//! nvkm/falcon/fw.c and nvkm/subdev/acr/gp102.c. This module writes host buffers.

use core::ops::Range;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    Firmware,
    Region,
    Placement,
    Output,
}

pub struct AcrFirmware<'a> {
    pub bootloader: &'a [u8],
    pub boot_address: u32,
    non_secure_code: Range<u32>,
    secure_code: Range<u32>,
    dmem: Range<u32>,
    image: &'a [u8],
    signature_offset: usize,
    production: &'a [u8],
    debug: &'a [u8],
    stock_load: bool,
}

/// Raw GP107 OBJACR+0x1f0 assets from NVIDIA driver 580.178.04 bundle 0x1143150.
/// The separate SEC2 bootloader is identical in NVIDIA's tagged bundle and
/// the installed GP107 Linux firmware container.
pub struct StockLoad<'a> {
    pub image: &'a [u8],
    pub layout: &'a [u8],
    pub production: &'a [u8],
    pub debug: &'a [u8],
    pub patch_location: &'a [u8],
    pub patch_index: &'a [u8],
}

struct Container<'a> {
    header: &'a [u8],
    image: &'a [u8],
    /// Nouveau's early-release format (bin_magic 0x3b1d14f0): the HS header holds the patch
    /// location and signature index themselves instead of their file offsets
    /// (nvkm/falcon/fw.c nvkm_falcon_fw_ctor_hs).
    direct: bool,
}

/// nvfw_bin_hdr.bin_magic of the early firmware releases NVIDIA made for Nouveau.
const EARLY_RELEASE_MAGIC: u32 = 0x3b1d_14f0;

fn u32_at(data: &[u8], offset: usize) -> Result<u32, Error> {
    let bytes = slice(data, offset, 4)?;
    Ok(u32::from_le_bytes(
        bytes.try_into().map_err(|_| Error::Firmware)?,
    ))
}

fn slice(data: &[u8], at: usize, size: usize) -> Result<&[u8], Error> {
    data.get(at..at.checked_add(size).ok_or(Error::Firmware)?)
        .ok_or(Error::Firmware)
}

fn container(data: &[u8], header_len: usize) -> Result<Container<'_>, Error> {
    // Nouveau accepts both bin_magic values and checks neither bin_ver nor bin_size for the early
    // format; the 0x10de checks below are unchanged for the chips that already use them.
    let direct = u32_at(data, 0)? == EARLY_RELEASE_MAGIC;
    if !direct
        && (u32_at(data, 0)? != 0x10de
            || u32_at(data, 4)? != 1
            || u32_at(data, 8)? as usize != data.len())
    {
        return Err(Error::Firmware);
    }
    Ok(Container {
        header: slice(data, u32_at(data, 12)? as usize, header_len)?,
        image: slice(data, u32_at(data, 16)? as usize, u32_at(data, 20)? as usize)?,
        direct,
    })
}

fn segment(start: u32, len: u32, image_len: usize) -> Result<Range<u32>, Error> {
    let end = start.checked_add(len).ok_or(Error::Firmware)?;
    if len == 0 || end as usize > image_len {
        return Err(Error::Firmware);
    }
    Ok(start..end)
}

fn parse_bootloader(data: &[u8]) -> Result<(&[u8], u32), Error> {
    let boot = container(data, 24)?;
    let address = u32_at(boot.header, 0)?
        .checked_mul(256)
        .ok_or(Error::Firmware)?;
    let code = slice(
        boot.image,
        u32_at(boot.header, 8)? as usize,
        u32_at(boot.header, 12)? as usize,
    )?;
    Ok((code, address))
}

impl<'a> AcrFirmware<'a> {
    pub fn parse(ucode: &'a [u8], bootloader: &'a [u8]) -> Result<Self, Error> {
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        let code = container(ucode, 32)?;
        let load = slice(
            ucode,
            u32_at(code.header, 24)? as usize,
            u32_at(code.header, 28)? as usize,
        )?;
        let apps = u32_at(load, 16)? as usize;
        if apps != 1 || u32_at(code.header, 4)? != 16 || u32_at(code.header, 12)? != 16 {
            return Err(Error::Firmware);
        }
        let non_secure_code = segment(u32_at(load, 0)?, u32_at(load, 4)?, code.image.len())?;
        let secure_code = segment(u32_at(load, 20)?, u32_at(load, 24)?, code.image.len())?;
        let dmem = segment(u32_at(load, 8)?, u32_at(load, 12)?, code.image.len())?;
        let indirect = |field| {
            let value = u32_at(code.header, field)?;
            if code.direct {
                Ok(value)
            } else {
                u32_at(ucode, value as usize)
            }
        };
        let signature = |offset| {
            let index = indirect(20)?;
            let base = u32_at(code.header, offset)?
                .checked_add(index)
                .ok_or(Error::Firmware)?;
            slice(ucode, base as usize, 16)
        };
        let signature_offset = indirect(16)? as usize;
        if signature_offset < dmem.start as usize
            || signature_offset.checked_add(16).ok_or(Error::Firmware)? > dmem.end as usize
        {
            return Err(Error::Firmware);
        }
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: code.image,
            signature_offset,
            production: signature(8)?,
            debug: signature(0)?,
            stock_load: false,
        })
    }

    /// Decode NVIDIA's raw tagged high-security image with the shared GP107 Linux
    /// SEC2 bootloader container. Region and signature preparation then use
    /// the same code as the legacy Linux image.
    #[inline(never)]
    pub fn parse_stock_load(load: &StockLoad<'a>, bootloader: &'a [u8]) -> Result<Self, Error> {
        if load.layout.len() != 36
            || load.production.len() != 16
            || load.debug.len() != 16
            || load.patch_location.len() != 4
            || load.patch_index.len() != 4
            || u32_at(load.layout, 16)? != 1
            || u32_at(load.patch_index, 0)? != 0
        {
            return Err(Error::Firmware);
        }
        let part = |offset, length| {
            segment(
                u32_at(load.layout, offset)?,
                u32_at(load.layout, length)?,
                load.image.len(),
            )
        };
        let non_secure_code = part(0, 4)?;
        let secure_code = part(20, 24)?;
        let dmem = part(8, 12)?;
        let signature_offset = u32_at(load.patch_location, 0)? as usize;
        if signature_offset < dmem.start as usize
            || signature_offset.checked_add(16).ok_or(Error::Firmware)? > dmem.end as usize
        {
            return Err(Error::Firmware);
        }
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: load.image,
            signature_offset,
            production: load.production,
            debug: load.debug,
            stock_load: true,
        })
    }

    pub fn non_secure_code(&self) -> Range<u32> {
        self.non_secure_code.clone()
    }

    pub fn secure_code(&self) -> Range<u32> {
        self.secure_code.clone()
    }

    pub fn dmem(&self) -> Range<u32> {
        self.dmem.clone()
    }

    pub fn image_size(&self) -> usize {
        self.image.len()
    }

    /// Image offset where the selected 16-byte HS signature is installed (the patch location).
    pub fn signature_offset(&self) -> usize {
        self.signature_offset
    }

    /// Prepares the ACR *load* image with the actual GPU addresses. The region
    /// descriptor belongs to writable firmware data. No payload is executed
    /// until a hardware backend binds and starts the bootloader.
    pub fn prepare_load(
        &self,
        shadow: u64,
        protected: u64,
        size: u32,
        debug_device: bool,
        output: &mut [u8],
    ) -> Result<(), Error> {
        const ALIGNMENT: u64 = 0x40000;
        let end = protected
            .checked_add(u64::from(size))
            .ok_or(Error::Region)?;
        if size == 0
            || (shadow | protected | u64::from(size)) & (ALIGNMENT - 1) != 0
            || shadow.checked_add(u64::from(size)) != Some(protected)
            || end >> 8 > u64::from(u32::MAX)
        {
            return Err(Error::Region);
        }
        let offset = self.dmem.start as usize;
        let descriptor_end = offset.checked_add(0x23c).ok_or(Error::Firmware)?;
        if descriptor_end > self.dmem.end as usize {
            return Err(Error::Firmware);
        }
        let fields = [
            (0x210, 1),
            (0x21c, 2),
            (0x220, (protected >> 8) as u32),
            (0x224, (end >> 8) as u32),
            (0x228, 1),
            (0x22c, if self.stock_load { 0xc } else { 0xf }),
            (0x230, 0xc),
            (0x234, 2),
            (0x238, (shadow >> 8) as u32),
        ];
        let signature_end = self.signature_offset + self.production.len();
        if fields.iter().any(|&(field, _)| {
            let start = offset + field;
            self.signature_offset < start + 4 && start < signature_end
        }) {
            return Err(Error::Firmware);
        }
        let output = self.copy_signed_image(debug_device, output)?;
        let descriptor = &mut output[offset..descriptor_end];
        for (offset, value) in fields {
            descriptor[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    }
    /// Prepares a gm200-style (GP100) ACR *load* image: the version-0 `struct flcn_acr_desc`
    /// region fields that Nouveau's gm200_acr_load_setup writes (nvkm/subdev/acr/gm200.c,
    /// include/nvfw/acr.h). There is one protected region and no shadow copy.
    pub fn prepare_load_gm200(
        &self,
        wpr: u64,
        size: u32,
        debug_device: bool,
        output: &mut [u8],
    ) -> Result<(), Error> {
        const ALIGNMENT: u64 = 0x40000;
        let end = wpr.checked_add(u64::from(size)).ok_or(Error::Region)?;
        if size == 0
            || (wpr | u64::from(size)) & (ALIGNMENT - 1) != 0
            || end >> 8 > u64::from(u32::MAX)
            || self.stock_load
        {
            return Err(Error::Region);
        }
        let offset = self.dmem.start as usize;
        let descriptor_end = offset.checked_add(GM200_DESC_END).ok_or(Error::Firmware)?;
        if descriptor_end > self.dmem.end as usize {
            return Err(Error::Firmware);
        }
        let fields = gm200_load_fields(wpr, end);
        let signature_end = self.signature_offset + self.production.len();
        if fields.iter().any(|&(field, _)| {
            let start = offset + field;
            self.signature_offset < start + 4 && start < signature_end
        }) {
            return Err(Error::Firmware);
        }
        let output = self.copy_signed_image(debug_device, output)?;
        let descriptor = &mut output[offset..descriptor_end];
        for (offset, value) in fields {
            descriptor[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    }

    /// Copies an unmodified ACR unload payload and installs its selected signature.
    pub fn prepare_unload(&self, debug_device: bool, output: &mut [u8]) -> Result<(), Error> {
        self.copy_signed_image(debug_device, output).map(|_| ())
    }

    fn copy_signed_image<'b>(
        &self,
        debug_device: bool,
        output: &'b mut [u8],
    ) -> Result<&'b mut [u8], Error> {
        let output = output.get_mut(..self.image.len()).ok_or(Error::Output)?;
        for (byte, source) in output.iter_mut().zip(self.image.iter()) {
            *byte = core::hint::black_box(*source);
        }
        let signature = if debug_device {
            self.debug
        } else {
            self.production
        };
        for (byte, source) in output[self.signature_offset..self.signature_offset + signature.len()]
            .iter_mut()
            .zip(signature.iter())
        {
            *byte = core::hint::black_box(*source);
        }
        Ok(output)
    }

    pub const fn boot_descriptor_bytes(&self) -> usize {
        if self.stock_load {
            0x54
        } else {
            0x4c
        }
    }

    /// Packed v1 Falcon bootloader DMEM record, interpreted by the signed
    /// bootloader. The two DMA addresses use the bound GPU virtual address space.
    pub fn boot_descriptor(&self, image_address: u64, output: &mut [u8]) -> Result<(), Error> {
        if output.len() != self.boot_descriptor_bytes() {
            return Err(Error::Output);
        }
        if image_address & 0xff != 0 {
            return Err(Error::Placement);
        }
        let data_address = image_address
            .checked_add(u64::from(self.dmem.start))
            .ok_or(Error::Placement)?;
        let secure_offset = self
            .secure_code
            .start
            .checked_next_multiple_of(0x100)
            .ok_or(Error::Firmware)?;
        for word in output.as_chunks_mut::<4>().0 {
            word.copy_from_slice(&core::hint::black_box(0u32).to_le_bytes());
        }
        for (offset, value) in [
            (32, 1),
            (36, image_address as u32),
            (40, (image_address >> 32) as u32),
            (44, self.non_secure_code.start),
            (48, self.non_secure_code.end - self.non_secure_code.start),
            (52, secure_offset),
            (56, self.secure_code.end - self.secure_code.start),
            (64, data_address as u32),
            (68, (data_address >> 32) as u32),
            (72, self.dmem.end - self.dmem.start),
        ] {
            output[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    }
}

/// Offsets in the version-0 `struct flcn_acr_desc` (include/nvfw/acr.h): a 0x200-byte reserved
/// union, then wpr_region_id, wpr_offset, mmu_mem_range, regions.no_regions and region_props[0]
/// (start_addr, end_addr, region_id, read_mask, write_mask, client_mask).
pub mod gm200_desc {
    pub const WPR_REGION_ID: usize = 0x200;
    pub const WPR_OFFSET: usize = 0x204;
    pub const MMU_MEM_RANGE: usize = 0x208;
    pub const NO_REGIONS: usize = 0x20c;
    pub const REGION0_START: usize = 0x210;
    pub const REGION0_END: usize = 0x214;
    pub const REGION0_ID: usize = 0x218;
    pub const REGION0_READ_MASK: usize = 0x21c;
    pub const REGION0_WRITE_MASK: usize = 0x220;
    pub const REGION0_CLIENT_MASK: usize = 0x224;
}

const GM200_DESC_END: usize = gm200_desc::REGION0_CLIENT_MASK + 4;

/// gm200_acr_load_setup: wpr_region_id 1, two regions, region 0 = [start, end) >> 8 with id 1,
/// read mask 0xf, write mask 0xc, client mask 0x2.
pub const fn gm200_load_fields(wpr: u64, end: u64) -> [(usize, u32); 8] {
    use gm200_desc::*;
    [
        (WPR_REGION_ID, 1),
        (NO_REGIONS, 2),
        (REGION0_START, (wpr >> 8) as u32),
        (REGION0_END, (end >> 8) as u32),
        (REGION0_ID, 1),
        (REGION0_READ_MASK, 0xf),
        (REGION0_WRITE_MASK, 0xc),
        (REGION0_CLIENT_MASK, 0x2),
    ]
}

/// The two graphics processors GP107 asks SEC2 to bootstrap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphicsFalcon {
    Fecs,
    Gpccs,
}

impl GraphicsFalcon {
    fn id(self) -> u32 {
        match self {
            Self::Fecs => 2,
            Self::Gpccs => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootstrapReplyError {
    UnexpectedReply,
    Firmware(u32),
}

/// The GP107 SEC2 queue owns the lifetime of this sequence ID. The command
/// requests a reset and an interrupt on completion. Wire format reference:
/// Nouveau Linux v6.8 include/nvfw/sec2.h and nvkm/falcon/cmdq.c.
pub fn bootstrap_command(falcon: GraphicsFalcon, sequence: u8) -> [u8; 16] {
    let mut command = [0; 16];
    command[..4].copy_from_slice(&[8, 16, 3, sequence]);
    command[12..].copy_from_slice(&falcon.id().to_le_bytes());
    command
}

/// A reply is accepted only for the outstanding sequence and requested Falcon.
pub fn check_bootstrap_reply(
    reply: &[u8],
    falcon: GraphicsFalcon,
    sequence: u8,
) -> Result<(), BootstrapReplyError> {
    let bad = BootstrapReplyError::UnexpectedReply;
    if reply.len() != 16
        || reply[0] != 8
        || reply[1] != 16
        || reply[3] != sequence
        || reply[4] != 0
        || u32_at(reply, 12).map_err(|_| bad)? != falcon.id()
    {
        return Err(bad);
    }
    match u32_at(reply, 8).map_err(|_| bad)? {
        0 => Ok(()),
        status => Err(BootstrapReplyError::Firmware(status)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gm200_descriptor_matches_flcn_acr_desc_v0() {
        // struct flcn_acr_desc: union { u8 reserved_dmem[0x200]; u32 signatures[4]; }, then u32
        // wpr_region_id, wpr_offset, mmu_mem_range, regions { u32 no_regions; props[2] of six u32 }.
        assert_eq!(gm200_desc::WPR_REGION_ID, 0x200);
        assert_eq!(gm200_desc::NO_REGIONS, 0x200 + 3 * 4);
        assert_eq!(gm200_desc::REGION0_START, 0x200 + 4 * 4);
        assert_eq!(gm200_desc::REGION0_CLIENT_MASK, 0x200 + 9 * 4);
        let fields = gm200_load_fields(0x3_f800_0000, 0x3_f804_0000);
        assert_eq!(
            fields,
            [
                (0x200, 1),
                (0x20c, 2),
                (0x210, 0x03f8_0000),
                (0x214, 0x03f8_0400),
                (0x218, 1),
                (0x21c, 0xf),
                (0x220, 0xc),
                (0x224, 0x2),
            ]
        );
    }

    #[test]
    fn early_release_container_uses_direct_patch_fields() {
        extern crate std;
        use std::vec;
        // bin header (magic 0x3b1d14f0), HS header at 0x20, load header at 0x40, image at 0x100.
        let mut file = vec![0u8; 0x100 + 0x600];
        let put =
            |file: &mut [u8], at: usize, v: u32| file[at..at + 4].copy_from_slice(&v.to_le_bytes());
        for (at, v) in [
            (0, 0x3b1d_14f0),
            (4, 7),
            (8, 0),
            (12, 0x20),
            (16, 0x100),
            (20, 0x600),
        ] {
            put(&mut file, at, v);
        }
        // nvfw_hs_header: sig_dbg_offset, sig_dbg_size, sig_prod_offset, sig_prod_size,
        // patch_loc, patch_sig, hdr_offset, hdr_size.
        for (i, v) in [0x60, 16, 0x70, 16, 0x300, 0, 0x40, 0x24]
            .into_iter()
            .enumerate()
        {
            put(&mut file, 0x20 + 4 * i, v);
        }
        // nvfw_hs_load_header: non_sec_code_off/size, data_dma_base/size, num_apps, apps[0], apps[1].
        for (i, v) in [0, 0x100, 0x200, 0x400, 1, 0x100, 0x100]
            .into_iter()
            .enumerate()
        {
            put(&mut file, 0x40 + 4 * i, v);
        }
        file[0x70..0x80].fill(0xa5);
        let mut boot = vec![0u8; 0x40 + 0x100];
        for (at, v) in [
            (0, 0x3b1d_14f0),
            (12, 0x18),
            (16, 0x40),
            (20, 0x100),
            (0x18, 0xfd),
            (0x24, 0x100),
        ] {
            put(&mut boot, at, v);
        }
        let acr = AcrFirmware::parse(&file, &boot).expect("early-release container");
        assert_eq!(acr.signature_offset, 0x300);
        assert_eq!(acr.boot_address, 0xfd00);
        let mut out = vec![0u8; acr.image_size()];
        acr.prepare_load_gm200(0x3_f800_0000, 0x40000, false, &mut out)
            .unwrap();
        assert_eq!(&out[0x300..0x310], &[0xa5; 16]);
        assert_eq!(
            u32::from_le_bytes(out[0x200 + 0x210..0x200 + 0x214].try_into().unwrap()),
            0x03f8_0000
        );
        assert_eq!(
            u32::from_le_bytes(out[0x200 + 0x224..0x200 + 0x228].try_into().unwrap()),
            2
        );
    }

    #[test]
    fn gp107_sec2_checks_falcon_sequence_and_status() {
        for (falcon, id) in [(GraphicsFalcon::Fecs, 2), (GraphicsFalcon::Gpccs, 3)] {
            assert_eq!(
                bootstrap_command(falcon, 11),
                [8, 16, 3, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0]
            );
            let mut reply = [8, 16, 0, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0];
            assert_eq!(check_bootstrap_reply(&reply, falcon, 11), Ok(()));
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 12),
                Err(BootstrapReplyError::UnexpectedReply)
            );
            reply[8] = 5;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::Firmware(5))
            );
            reply[12] ^= 1;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::UnexpectedReply)
            );
        }
    }
}

#[cfg(test)]
mod load_signature_tests {
    use super::*;

    #[test]
    fn load_rejects_a_signature_slot_that_overlaps_descriptor_fields() {
        let image = [0; 0x400];
        let signature = [0x5a; 16];
        let mut output = [0xff; 0x400];
        let mut firmware = AcrFirmware {
            bootloader: &[],
            boot_address: 0,
            non_secure_code: 0..4,
            secure_code: 4..8,
            dmem: 0x100..0x400,
            image: &image,
            signature_offset: 0x310,
            production: &signature,
            debug: &signature,
            stock_load: false,
        };
        for stock_load in [false, true] {
            firmware.stock_load = stock_load;
            firmware.signature_offset = 0x310;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Err(Error::Firmware)
            );
            firmware.signature_offset = 0x180;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Ok(())
            );
            assert_eq!(output[0x180..0x190], signature);
        }
    }
}
