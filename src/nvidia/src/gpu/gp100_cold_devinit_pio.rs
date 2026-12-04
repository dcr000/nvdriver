//! Offline-only GP100 PMU Falcon register adapter for `gp100_cold_devinit`.
//!
//! The register sequence is tied to Linux Nouveau v6.8:
//! * `nvkm/subdev/devinit/gm200.c` for DEVINIT/PRE_OS and execution;
//! * `nvkm/falcon/gm200.c` for PIO and reset/scrub semantics;
//! * `nvkm/subdev/pmu/gm200.c` for the GP100 PMU Falcon function table;
//! * `nvkm/subdev/mc/{base,gk104,gp100,nv04}.c` for PMU reset mask `0x2000`.
//!
//! The generic register interface has two explicit constructors: `fake_only`
//! for tests and `driver_owned` for the dedicated GP100 VFIO owner.  It is not
//! a blanket bridge from the ordinary runtime register interface.

use super::gp100_cold_devinit::{Phase, Transport};

pub const PMU_BASE: u32 = 0x0010_a000;
const PMC_ENABLE: u32 = 0x0000_0200;
const PMC_ENABLE_PMU: u32 = 0x0000_2000;
const IRQMCLR: u32 = PMU_BASE + 0x014;
const MAILBOX0: u32 = PMU_BASE + 0x040;
const ITFEN: u32 = PMU_BASE + 0x048;
const BOOT0: u32 = 0x0000_0000;
const BOOT0_ALIAS: u32 = PMU_BASE + 0x084;
const CPUCTL: u32 = PMU_BASE + 0x100;
const BOOTVEC: u32 = PMU_BASE + 0x104;
const DMACTL: u32 = PMU_BASE + 0x10c;
const IMEMC: u32 = PMU_BASE + 0x180;
const IMEMD: u32 = PMU_BASE + 0x184;
const IMEMT: u32 = PMU_BASE + 0x188;
const DMEMC: u32 = PMU_BASE + 0x1c0;
const DMEMD: u32 = PMU_BASE + 0x1c4;
const AINCW: u32 = 1 << 24;
const AINCR: u32 = 1 << 25;
const SECURE: u32 = 1 << 28;

pub trait RegisterIo {
    type Error;
    fn read32(&mut self, register: u32) -> Result<u32, Self::Error>;
    fn write32(&mut self, register: u32, value: u32) -> Result<(), Self::Error>;
    fn wait_one_ms(&mut self) -> Result<(), Self::Error>;
}
/// Backward-compatible test name; production code uses `RegisterIo` directly.
pub use RegisterIo as FakeRegisterIo;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    Io {
        register: u32,
        error: E,
    },
    Readback {
        register: u32,
        expected: u32,
        actual: u32,
    },
    Sentinel {
        register: u32,
        value: u32,
    },
    ScrubTimeout {
        samples: u32,
        last: u32,
    },
    NonContiguous {
        expected: u32,
        actual: u32,
    },
    AddressOverflow {
        address: u32,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Evidence {
    pub sequence_complete: bool,
    /// Always false: fake-register completion is not physical POST evidence.
    pub physical_post_confirmed: bool,
    pub resets: u32,
    pub reads: u32,
    pub writes: u32,
}

pub struct Backend<F> {
    io: F,
    phase: Phase,
    imem_next: Option<(u32, bool)>,
    dmem_next: Option<u32>,
    evidence: Evidence,
}

impl<F> Backend<F> {
    pub fn fake_only(io: F) -> Self {
        Self {
            io,
            phase: Phase::Validate,
            imem_next: None,
            dmem_next: None,
            evidence: Evidence {
                sequence_complete: false,
                physical_post_confirmed: false,
                resets: 0,
                reads: 0,
                writes: 0,
            },
        }
    }

    pub fn driver_owned(io: F) -> Self {
        Self::fake_only(io)
    }

    pub fn evidence(&self) -> Evidence {
        self.evidence
    }

    pub fn into_inner(self) -> F {
        self.io
    }
}

impl<F: RegisterIo> Backend<F> {
    fn read(&mut self, register: u32) -> Result<u32, Error<F::Error>> {
        let value = self
            .io
            .read32(register)
            .map_err(|error| Error::Io { register, error })?;
        self.evidence.reads += 1;
        if value == u32::MAX || value >> 16 == 0xbadf {
            return Err(Error::Sentinel { register, value });
        }
        Ok(value)
    }

    fn write(&mut self, register: u32, value: u32) -> Result<(), Error<F::Error>> {
        self.io
            .write32(register, value)
            .map_err(|error| Error::Io { register, error })?;
        self.evidence.writes += 1;
        Ok(())
    }

    fn write_checked(&mut self, register: u32, value: u32) -> Result<(), Error<F::Error>> {
        self.write(register, value)?;
        let actual = self.read(register)?;
        if actual != value {
            return Err(Error::Readback {
                register,
                expected: value,
                actual,
            });
        }
        Ok(())
    }

    fn masked_checked(
        &mut self,
        register: u32,
        mask: u32,
        value: u32,
    ) -> Result<(), Error<F::Error>> {
        let old = self.read(register)?;
        let new = old & !mask | value & mask;
        self.write(register, new)?;
        let actual = self.read(register)?;
        if actual & mask != value & mask {
            return Err(Error::Readback {
                register,
                expected: value & mask,
                actual: actual & mask,
            });
        }
        Ok(())
    }

    fn reset(&mut self) -> Result<(), Error<F::Error>> {
        // gm200_flcn_disable: interface off, interrupts cleared, PMU MC gate off.
        self.masked_checked(ITFEN, 0x3, 0)?;
        // IRQMCLR is W1C. Nouveau does not define a stable readback value, so
        // perform the write but deliberately do not claim semantic readback.
        self.write(IRQMCLR, u32::MAX)?;
        self.masked_checked(PMC_ENABLE, PMC_ENABLE_PMU, 0)?;

        // gm200_flcn_enable + gp100_mc(gk104_mc_reset): gate on and flush read.
        self.masked_checked(PMC_ENABLE, PMC_ENABLE_PMU, PMC_ENABLE_PMU)?;

        // gm200_flcn_reset_wait_mem_scrubbing: at most 10 one-ms waits.
        let mut samples = 0;
        loop {
            samples += 1;
            let value = self.read(DMACTL)?;
            if value & 0x6 == 0 {
                break;
            }
            if samples > 10 {
                return Err(Error::ScrubTimeout {
                    samples,
                    last: value,
                });
            }
            self.io.wait_one_ms().map_err(|error| Error::Io {
                register: DMACTL,
                error,
            })?;
        }

        // Nouveau copies BOOT0 into the Falcon alias register after scrub.
        let boot0 = self.read(BOOT0)?;
        self.write_checked(BOOT0_ALIAS, boot0)?;
        self.imem_next = None;
        self.dmem_next = None;
        self.evidence.resets += 1;
        Ok(())
    }
}

impl<F: RegisterIo> Transport for Backend<F> {
    type Error = Error<F::Error>;

    fn phase(&mut self, phase: Phase) {
        self.phase = phase;
        if matches!(phase, Phase::DevinitLoad | Phase::PreOsLoad) {
            self.imem_next = None;
            self.dmem_next = None;
        }
        if phase == Phase::Complete {
            self.evidence.sequence_complete = true;
        }
    }

    fn reset_pmu(&mut self) -> Result<(), Self::Error> {
        self.reset()
    }

    fn write_imem_word(
        &mut self,
        destination: u32,
        word: u32,
        secure: bool,
    ) -> Result<(), Self::Error> {
        if let Some((expected, _same_secure)) = self.imem_next {
            if destination != expected && destination & 0xff != 0 {
                return Err(Error::NonContiguous {
                    expected,
                    actual: destination,
                });
            }
            // A contiguous boot-to-code transition legitimately changes the
            // secure bit and starts a new IMEM control stream.
        }
        let start = self
            .imem_next
            .is_none_or(|(next, old)| next != destination || old != secure);
        if start {
            let control = AINCW | destination | if secure { SECURE } else { 0 };
            self.write_checked(IMEMC, control)?;
        }
        if destination & 0xff == 0 {
            self.write_checked(IMEMT, destination >> 8)?;
        }
        // Nouveau writes the data port without a semantic readback contract.
        self.write(IMEMD, word)?;
        self.imem_next = Some((
            destination.checked_add(4).ok_or(Error::AddressOverflow {
                address: destination,
            })?,
            secure,
        ));
        Ok(())
    }

    fn write_dmem_word(&mut self, destination: u32, word: u32) -> Result<(), Self::Error> {
        if self.dmem_next != Some(destination) {
            self.write_checked(DMEMC, AINCW | destination)?;
        }
        self.write(DMEMD, word)?;
        self.dmem_next = Some(destination.checked_add(4).ok_or(Error::AddressOverflow {
            address: destination,
        })?);
        Ok(())
    }

    fn read_dmem_word(&mut self, address: u32) -> Result<u32, Self::Error> {
        self.write_checked(DMEMC, AINCR | address)?;
        self.dmem_next = None;
        self.read(DMEMD)
    }

    fn write_devinit_status(&mut self, value: u32) -> Result<(), Self::Error> {
        self.write_checked(MAILBOX0, value)
    }

    fn read_devinit_status(&mut self) -> Result<u32, Self::Error> {
        self.read(MAILBOX0)
    }

    fn execute(&mut self, entry: u32) -> Result<(), Self::Error> {
        self.write_checked(BOOTVEC, entry)?;
        self.write_checked(DMACTL, 0)?;
        // CPUCTL changes as soon as execution begins. Nouveau supplies no
        // stable post-write value, so do not invent a live readback predicate.
        self.write(CPUCTL, 2)
    }

    fn wait_one_ms(&mut self) -> Result<(), Self::Error> {
        self.io.wait_one_ms().map_err(|error| Error::Io {
            register: MAILBOX0,
            error,
        })
    }
}
