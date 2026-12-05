//! Kernel side of `nv_rs_core::gpu::gp100_gating`: the opt-in clock-gating words of a Tesla P100
//! (module parameter `gp100_gating`, default 0). Called once per GP100 start from
//! `gp107_firmware::start_graphics`, right after the GP100 graphics init, under the BAR0 lock.
//! With the parameter at 0 there is no register access and no note.
use core::ffi::c_void;

use nv_rs_core::gpu::gp100_gating::{self as gating, GateIo};

use crate::gpu::LockedGpuRegisters;

unsafe extern "C" {
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_gp100_gating() -> u32;
}

struct KernelIo<'a> {
    guard: &'a mut LockedGpuRegisters,
    pci: *mut c_void,
}

impl GateIo for KernelIo<'_> {
    fn read32(&mut self, register: u32) -> Result<u32, i32> {
        self.guard.read(register)
    }

    fn write32(&mut self, register: u32, value: u32) -> Result<(), i32> {
        self.guard.write(register, value)
    }

    fn note(&mut self, code: u32, value: u32) {
        unsafe { nv_rs_bringup_note(self.pci, code, value) };
    }
}

/// Applies `gp100_gating`. Never fails the start: the result is in notes `0x4c47_0470..`.
#[inline(never)]
pub(crate) fn apply(guard: &mut LockedGpuRegisters) {
    let bits = unsafe { nv_rs_gp100_gating() };
    if bits == 0 {
        return;
    }
    let pci = guard.pci_token();
    let mut io = KernelIo { guard, pci };
    let _ = gating::apply(&mut io, bits);
}
