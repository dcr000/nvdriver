//! The BAR2 address space of GP100, for buffers that the GPU finds by a BAR2 address.
//!
//! Pascal's replayable fault ring takes its buffer as a BAR2 virtual address (`uvm::gp100_fault_ring`),
//! so this space has to be bound before that ring can start. The steps are those of `bar2_setup` with
//! the choices of a Pascal chip: flushes through register 0x70000 and no flush page
//! (`FlushPointer::Absent`), and no hidden range, which only Volta's fault method buffers use.
//!
//! Nouveau binds BAR2 the same way (`nvkm/subdev/bar/gf100.c` and `gm107.c`, Linux v6.8, MIT): 0x1714
//! takes bit 31 and the address of the instance block >> 12, bits 3:2 of 0x1710 read 0 when the bind
//! is done, and clearing bit 31 of 0x1714 unbinds. `bar2_setup` sets bit 30 as well
//! (`DEBUG_CYA_OFF`), as `kbusBindBar2_GM107` in NVIDIA's `kern_bus_gm107.c` does
//! (open-gpu-kernel-modules 580.178.04, MIT).
use super::bar2_setup::{self, Error, FlushPointer, Inputs, Io, Plan};
use super::{encode_pte, placement, pramin, Aperture, Architecture, Protection, Pte, K4};
use crate::rmapi::status::INVALID_STATE;
use nv_rs_abi::NvStatus;

const WINDOW: u32 = 0x1700;

/// Video memory of the space: two instance block slots (the first is BAR1's and stays unused), four
/// directory pages, sixteen page tables for 32 MiB, and the page that [`bind`] tests the mapping with.
pub const MEMORY_BYTES: u64 = 23 * K4;

/// The layout of the space in [`MEMORY_BYTES`] of video memory at `memory`. Refused while BAR2 is
/// bound: then it has another owner.
pub fn plan<I: Io>(io: &mut I, memory: u64) -> Result<Plan, Error> {
    if bar2_setup::is_bound(io)? {
        return Err(Error::Register(NvStatus::STATE_IN_USE));
    }
    Plan::build(
        Inputs {
            visible_limit: placement::DEFAULT_VISIBLE_LIMIT,
            hidden_base: 0,
            hidden_limit: 0,
            rm_aperture_limit: placement::DEFAULT_RM_APERTURE_LIMIT,
            reserved_base: memory,
            default_window: memory & !0xffff,
            flush_page: 0,
            verify_page: memory + MEMORY_BYTES - K4,
        },
        FlushPointer::Absent,
    )
}

/// Builds the page levels, binds them and proves with one page that words get through in both
/// directions. The caller maps `plan.bar2_mapping_bytes()` of the aperture before this, and calls
/// `bar2_setup::unbind_checked` after an error and at teardown. The PRAMIN window is put back.
pub fn bind<I: Io>(io: &mut I, plan: &Plan) -> Result<(), Error> {
    with_window(io, plan, |io, window| {
        bar2_setup::setup_gpu_va_space(io, window, plan)?;
        bar2_setup::commit(io, window, plan)?;
        // An unbound BAR2 addresses video memory directly: a store meant for a page table would then
        // land in somebody else's memory.
        if !bar2_setup::is_bound(io)? {
            return Err(Error::Register(INVALID_STATE));
        }
        bar2_setup::verify(io, window, plan)
    })
}

/// Runs `body` with the PRAMIN window on the memory of `plan`, and puts the window back.
fn with_window<I: Io>(
    io: &mut I,
    plan: &Plan,
    body: impl FnOnce(&mut I, &mut pramin::Window) -> Result<(), Error>,
) -> Result<(), Error> {
    let saved = io.read32(WINDOW).map_err(Error::Register)?;
    // The whole word, so that the window shows video memory whatever it showed before.
    let result = io
        .write32(WINDOW, (plan.inputs().default_window >> 16) as u32)
        .map_err(Error::Register)
        .and_then(|()| body(io, &mut pramin::Window::new()));
    let restored = io.write32(WINDOW, saved).map_err(Error::Register);
    result.and(restored)
}

/// Maps `bytes` of system memory at the bus address `address` into the bound space and returns their
/// BAR2 address. That is the first one above the part that the CPU maps, since only the GPU uses it.
/// After an error the caller has to call [`unmap_sysmem`].
pub fn map_sysmem<I: Io>(io: &mut I, plan: &Plan, address: u64, bytes: u64) -> Result<u64, Error> {
    write_sysmem_entries(io, plan, bytes, |offset| {
        encode_pte(
            Architecture::Pascal,
            Pte {
                address: address + offset,
                aperture: Aperture::SystemCoherent,
                protection: Protection::ReadWriteAtomic,
                cached: false,
                access_counters_disabled: false,
            },
            K4,
        )
        .map_err(|_| Error::Address)
    })?;
    Ok(plan.bar2_mapping_bytes())
}

/// Takes away what [`map_sysmem`] mapped. After an error the GPU may still reach the memory.
pub fn unmap_sysmem<I: Io>(io: &mut I, plan: &Plan, bytes: u64) -> Result<(), Error> {
    write_sysmem_entries(io, plan, bytes, |_| Ok(bar2_setup::SPARSE_PTE))
}

/// Writes the entries through the PRAMIN window, which also works when the CPU has no mapping of
/// BAR2 any more, and makes the GPU read them again.
fn write_sysmem_entries<I: Io>(
    io: &mut I,
    plan: &Plan,
    bytes: u64,
    entry: impl Fn(u64) -> Result<u64, Error>,
) -> Result<(), Error> {
    let first = plan.bar2_mapping_bytes();
    if bytes == 0 || !bytes.is_multiple_of(K4) || bytes > plan.va_limit() + 1 - first {
        return Err(Error::Layout);
    }
    with_window(io, plan, |io, window| {
        (0..bytes).step_by(K4 as usize).try_for_each(|offset| {
            let slot = plan.entry_vram_phys(first + offset)?;
            bar2_setup::pramin_write64(io, window, slot, entry(offset)?)
        })
    })?;
    bar2_setup::flush_bus(io)?;
    bar2_setup::invalidate_bar(io, plan)
}

#[cfg(test)]
#[path = "gp100_bar2_tests.rs"]
mod tests;
