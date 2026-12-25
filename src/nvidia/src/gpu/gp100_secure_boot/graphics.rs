// SPDX-License-Identifier: MIT
//! GR and PFIFO around the ACR's run: their reset, the MMU's debug buffers, and at the end the
//! start of GPCCS and FECS.
use super::{mask, memory::Layout, note, read, wait, Error, Host};
use crate::gpu::{
    bar0_poll::is_pri_fault_word,
    gr_golden::FECS_MAILBOX0,
    gv11b_gr::{
        FB_MMU_CTRL, FB_MMU_DEBUG_CTRL, FB_MMU_DEBUG_RD as FB_MMU_READ,
        FB_MMU_DEBUG_WR as FB_MMU_WRITE,
    },
    legacy_hal::pre_gsp_boot::{
        push_fecs_method, start_loaded_gpccs_fecs, valid_legacy_fecs_ctx_size, FALCON_CPUCTL,
        FECS_FALCON_BASE, FECS_METHOD_DISCOVER_IMAGE_SIZE, FECS_METHOD_DISCOVER_PM_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_ZCULL_IMAGE_SIZE, FECS_METHOD_WATCHDOG, FECS_WATCHDOG_TIMEOUT,
        GPCCS_FALCON_BASE, NV_PMC_ENABLE as PMC_ENABLE,
    },
};

const CTRL_BITS: u32 = 0x1800;
/// The size of the debug buffers in `FB_MMU_DEBUG_CTRL`.
const SIZE_BITS: u32 = 0x6_0000;

/// The largest context image that is taken: the 12 MiB that `rmapi_engine` has for the golden one,
/// from `GOLDEN_CTX_VA` to `GOLDEN_ATTRIB_CB_VA`. The main image of a Tesla P100 has 0xb0f00 bytes
/// with the FECS firmware of 580.178.04 and 0x15c600 with that of linux-firmware.
pub const MAX_IMAGE_BYTES: u32 = 0xc0_0000;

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
    if host.read32(PMC_ENABLE)? & bits != 0 {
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
        let [control, size, write, read] = self.0;
        mask(host, FB_MMU_CTRL, CTRL_BITS, control)?;
        host.write32(FB_MMU_WRITE, write)?;
        host.write32(FB_MMU_READ, read)?;
        mask(host, FB_MMU_DEBUG_CTRL, SIZE_BITS, size)?;
        let kept = host.read32(FB_MMU_CTRL)? & CTRL_BITS == control & CTRL_BITS
            && host.read32(FB_MMU_DEBUG_CTRL)? & SIZE_BITS == size & SIZE_BITS
            && host.read32(FB_MMU_WRITE)? == write
            && host.read32(FB_MMU_READ)? == read;
        if kept {
            Ok(())
        } else {
            Err(Error::Fault)
        }
    }
}

/// Bytes of FECS's context images.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContextSizes {
    pub main: u32,
    pub zcull: u32,
    pub pm: u32,
}

/// `gf100_gr_init_ctxctl_ext`: starts GPCCS and FECS and asks FECS for the context sizes.
///
/// GM107's start in `legacy_hal` ends the same way but keeps the CPU while it waits, and takes a
/// fault word for a dead card. FECS may answer with one while it starts, so the waits are own ones.
#[inline(never)]
pub fn start_falcons<H: Host>(host: &mut H) -> Result<ContextSizes, Error> {
    host.note(note::FALCONS_STARTED, 1);
    start_loaded_gpccs_fecs(host)?;
    let ready = wait(host, |host| {
        let value = host.read32(FECS_MAILBOX0)?;
        Ok(Some(value).filter(|value| value & 1 != 0 && !is_pri_fault_word(*value)))
    });
    match ready {
        Ok(value) => host.note(note::FECS_READY, value),
        Err(error) => {
            for (code, register) in (note::FECS_TIMEOUT..).zip([
                FECS_MAILBOX0,
                FECS_FALCON_BASE + FALCON_CPUCTL,
                GPCCS_FALCON_BASE + FALCON_CPUCTL,
            ]) {
                let value = host.read32(register).unwrap_or(u32::MAX);
                host.note(code, value);
            }
            return Err(error);
        }
    }
    push_fecs_method(host, FECS_METHOD_WATCHDOG, FECS_WATCHDOG_TIMEOUT)?;
    let mut sizes = [0; 3];
    for ((size, code), method) in sizes.iter_mut().zip(note::CONTEXT_SIZES..).zip([
        FECS_METHOD_DISCOVER_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_ZCULL_IMAGE_SIZE,
        FECS_METHOD_DISCOVER_PM_IMAGE_SIZE,
    ]) {
        push_fecs_method(host, method, 0)?;
        *size = wait(host, |host| {
            let value = host.read32(FECS_MAILBOX0)?;
            Ok(Some(value).filter(|value| *value != 0 && !is_pri_fault_word(*value)))
        })?;
        host.note(code, *size);
        if !valid_legacy_fecs_ctx_size(*size) || *size > MAX_IMAGE_BYTES {
            return Err(Error::Fault);
        }
    }
    let [main, zcull, pm] = sizes;
    Ok(ContextSizes { main, zcull, pm })
}
