//! Opt-in: the voltage curve of a GP100, calculated by the PMU's firmware during the signed start
//! (module parameter `gp100_voltage_curve`, default 0, needs `gp100_signed_gr=1`).
//!
//! The firmware first has to know the board. [`with_list`] reads the VBIOS and the fuses of the
//! voltage sensors and makes the list of `nv_rs_core::gpu::gp100_secure_boot::start_list` of them.
//! A card that does not fit starts without the list, as with the parameter's value 0; that is
//! decided before the start writes a register.
//!
//! Nothing here sets a voltage or a clock, and nothing uses the curve yet (stock divergence SD-262).
use crate::{
    devinit_bringup::{read_prom, HeapBuf},
    ga10x_gsp::Heap,
    gp100_signed_gr::log,
};
use core::{ffi::c_void, mem::MaybeUninit};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    gp100_board_records::VinFuses,
    gp100_card_records::{self as card, BoardParts, CardRecords},
    gp100_secure_boot::{
        start_list::{try_records, StartList, BUFFER_BYTES},
        Host,
    },
    gp100_vbios_tables::{Gp100Rom, Gp100Tables},
    pmu_clk_vf_status, rom_validate,
};

unsafe extern "C" {
    fn nv_rs_gp100_voltage_curve() -> bool;
}

/// Why the card starts without the list, a [`Refused`] value.
const NOTE_REFUSED: u32 = 0x4c47_03ac;
/// How many points of the curve have a voltage.
const NOTE_POINTS: u32 = 0x4c47_03ad;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
enum Refused {
    Memory = 1,
    /// The PROM does not read.
    Prom = 2,
    /// The checksum of the VBIOS image, or its headers. The image has all tables that are used.
    Checksum = 3,
    Tables = 4,
    /// The fuses of the voltage sensors, or their revision.
    Fuses = 5,
    /// Records of P-states, equations and sensors for the PMU.
    Perf = 6,
    /// The same of rails, regulators and voltage policies.
    Volt = 7,
    /// The same of clock domains and FLLs.
    Clk = 8,
    /// A group of the list has no records.
    List = 9,
}

impl From<card::Refused> for Refused {
    fn from(refused: card::Refused) -> Self {
        match refused {
            card::Refused::Table(_) => Self::Tables,
            card::Refused::Fuses(_) => Self::Fuses,
            card::Refused::Perf(_) => Self::Perf,
            card::Refused::Volt(_) => Self::Volt,
            card::Refused::Clk(_) => Self::Clk,
        }
    }
}

/// Calls `start` once: with the list when the parameter is on and this card has all records for it.
/// The PMU has to be stopped, because the VBIOS is read. That takes 65,536 register reads.
pub(super) fn with_list<H: Host, T, E>(
    host: &mut H,
    pci: *mut c_void,
    mut start: impl FnMut(&mut H, Option<StartList<'_>>) -> Result<T, E>,
) -> Result<T, E> {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    if unsafe { nv_rs_gp100_voltage_curve() } {
        match with_records(host, &mut start) {
            Ok(started) => return started,
            Err(refused) => {
                host.note(NOTE_REFUSED, refused as u32);
                let what = c"gp100_voltage_curve: this card starts without its voltage curve, see bringup note 4c4703ac";
                log(pci, what, -22);
            }
        }
    }
    start(host, None)
}

/// An error comes before `start` is called.
#[inline(never)]
fn with_records<H: Host, T, E>(
    host: &mut H,
    start: &mut impl FnMut(&mut H, Option<StartList<'_>>) -> Result<T, E>,
) -> Result<Result<T, E>, Refused> {
    let image = read_prom(&mut |at| host.read32(at).map_err(|_| -5));
    let image = image.map_err(|_| Refused::Prom)?;
    let image = image.as_slice();
    if !checksum_fits(image) {
        return Err(Refused::Checksum);
    }
    let rom = Gp100Rom::new(image).map_err(|_| Refused::Tables)?;
    let mut tables = no_tables().ok_or(Refused::Memory)?;
    tables.get().read(&rom).map_err(|_| Refused::Tables)?;
    let fuses = VinFuses::read(host).map_err(|_| Refused::Fuses)?;
    // SAFETY: all-zero is a valid `BoardParts`: integers only.
    let mut board = unsafe { Heap::<BoardParts>::zeroed() }.ok_or(Refused::Memory)?;
    // Borrowed where it is: a move of it would be a call of `memcpy`.
    let records = CardRecords::new(&rom, tables.as_ref(), &fuses, board.get());
    let records = records
        .as_ref()
        .map_err(|refused| Refused::from(*refused))?;
    let mut buffer = HeapBuf::alloc(BUFFER_BYTES).ok_or(Refused::Memory)?;
    let buffer: &mut [u8; BUFFER_BYTES] = buffer
        .as_mut_slice()
        .try_into()
        .map_err(|_| Refused::Memory)?;
    let mut answers = None;
    let mut list = StartList {
        records,
        buffer: &mut *buffer,
        answers: &mut answers,
    };
    // The start does this too, but for the start a missing record is an error.
    try_records(&mut list).map_err(|_| Refused::List)?;
    let started = start(host, Some(list));
    if started.is_ok() && answers.is_some() {
        host.note(NOTE_POINTS, points(buffer));
    }
    Ok(started)
}

/// The VBIOS image at the start of the PROM, which has all tables of the P100s that were read. The
/// check ends at the UEFI image behind it.
#[inline(never)]
fn checksum_fits(image: &[u8]) -> bool {
    const CHECKSUM: u32 = 1;
    rom_validate::validate(image, 0, CHECKSUM, false, [0; 0x58])
        .is_ok_and(|checked| checked.status == NvStatus::OK && checked.consumed != 0)
}

/// Empty tables: they are too large for the kernel's stack.
#[inline(never)]
fn no_tables<'a>() -> Option<Heap<Gp100Tables<'a>>> {
    // SAFETY: `MaybeUninit` takes any bit pattern. All-zero is a valid value of every field but the
    // three that borrow the ROM, as `Gp100Tables` says, and those are written before the storage
    // becomes one of `Gp100Tables`.
    unsafe {
        let mut storage = Heap::<MaybeUninit<Gp100Tables<'a>>>::zeroed()?;
        let tables = storage.get().as_mut_ptr();
        (&raw mut (*tables).base_clocks).write(Default::default());
        (&raw mut (*tables).thermal).write(Default::default());
        (&raw mut (*tables).vfe).write(Default::default());
        Heap::from_raw(storage.into_raw().cast())
    }
}

fn points(curve: &[u8]) -> u32 {
    let voltages = (0..2048).filter_map(|slot| pmu_clk_vf_status::point(curve, slot));
    voltages.filter(|point| point.volt_uv != 0).count() as u32
}

#[cfg(test)]
#[path = "gp100_clocks_tests.rs"]
mod tests;
