// SPDX-License-Identifier: MIT
//! GR and PFIFO around the ACR's run: their reset and the MMU's debug buffers.
use super::{mask, memory::Layout, read, Error, Host};
use crate::gpu::{
    gv11b_gr::{
        FB_MMU_CTRL, FB_MMU_DEBUG_CTRL, FB_MMU_DEBUG_RD as FB_MMU_READ,
        FB_MMU_DEBUG_WR as FB_MMU_WRITE,
    },
    legacy_hal::pre_gsp_boot::NV_PMC_ENABLE as PMC_ENABLE,
};

const CTRL_BITS: u32 = 0x1800;
/// The size of the debug buffers in `FB_MMU_DEBUG_CTRL`.
const SIZE_BITS: u32 = 0x6_0000;

/// A reset cycle of the engines with these `NV_PMC_ENABLE` bits.
pub fn cycle<H: Host>(host: &mut H, bits: u32) -> Result<(), Error> {
    for value in [0, bits] {
        mask(host, PMC_ENABLE, bits, value)?;
        host.read32(PMC_ENABLE)?;
        host.delay_us(2);
    }
    Ok(())
}

/// Puts these engines into reset, which stops FECS and GPCCS.
pub fn reset<H: Host>(host: &mut H, bits: u32) -> Result<(), Error> {
    mask(host, PMC_ENABLE, bits, 0)?;
    if read(host, PMC_ENABLE)? & bits != 0 {
        return Err(Error::Fault);
    }
    Ok(())
}

/// The hub MMU's debug buffers, which PGRAPH's setup copies into the GPC MMUs: `FB_MMU_CTRL`,
/// `FB_MMU_DEBUG_CTRL`, `FB_MMU_WRITE` and `FB_MMU_READ`.
#[derive(Clone, Copy, Debug)]
pub struct MmuBuffers([u32; 4]);

impl MmuBuffers {
    /// What is set now. The addresses belong to the previous driver.
    pub fn read<H: Host>(host: &mut H) -> Result<Self, Error> {
        let mut words = [0; 4];
        for (word, register) in
            words
                .iter_mut()
                .zip([FB_MMU_CTRL, FB_MMU_DEBUG_CTRL, FB_MMU_WRITE, FB_MMU_READ])
        {
            *word = read(host, register)?;
        }
        Ok(Self(words))
    }

    pub fn of(layout: Layout) -> Self {
        let [write, read] = [layout.mmu_write(), layout.mmu_read()].map(|at| (at >> 8) as u32);
        Self([0x1800, 0x4_0000, write, read])
    }

    pub fn write<H: Host>(self, host: &mut H) -> Result<(), Error> {
        let [control, size, write_at, read_at] = self.0;
        mask(host, FB_MMU_CTRL, CTRL_BITS, control)?;
        host.write32(FB_MMU_WRITE, write_at)?;
        host.write32(FB_MMU_READ, read_at)?;
        mask(host, FB_MMU_DEBUG_CTRL, SIZE_BITS, size)?;
        let kept = read(host, FB_MMU_CTRL)? & CTRL_BITS == control & CTRL_BITS
            && read(host, FB_MMU_DEBUG_CTRL)? & SIZE_BITS == size & SIZE_BITS
            && read(host, FB_MMU_WRITE)? == write_at
            && read(host, FB_MMU_READ)? == read_at;
        if kept {
            Ok(())
        } else {
            Err(Error::Fault)
        }
    }
}
