//! Pure GP100 cold DEVINIT/PRE_OS sequencer over an injected test transport.
//!
//! Source contract: Linux v6.8 `nvkm/subdev/devinit/gm200.c`:
//! `pmu_code` (lines 30-47), `pmu_data` (49-58), `pmu_args` (60-67),
//! `pmu_exec` (68-75), `pmu_load` (77-105), and
//! `gm200_devinit_post`/`gm200_devinit_preos` (107-165).
//! Parsing follows Linux v6.8 `nvkm/subdev/bios/pmu.c` `nvbios_pmuRm`.
//!
//! This module deliberately supplies no MMIO, DMA, timer, or live transport.

use super::gp100_vbios_devinit::{self, LoadPlan, PmuApplication, Region};

const DEVINIT_TYPE: u8 = 0x04;
const PRE_OS_TYPE: u8 = 0x01;
const PMU_TARGET: u8 = 0x01;
const DEVINIT_REQUEST: u32 = 0x0000_5000;
const DEVINIT_DONE: u32 = 0x0000_2000;
const NOUVEAU_TIMEOUT_MS: u32 = 2_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PostState {
    /// A trusted caller established that cold POST is required.
    Required,
    /// Any other state is outside this deliberately cold-only executor.
    NotRequiredOrUnknown,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Validate,
    DevinitReset,
    DevinitLoad,
    DevinitArguments,
    DevinitExecute,
    DevinitWait,
    PreOsReset,
    PreOsLoad,
    PreOsExecute,
    Complete,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanError {
    WrongApplication,
    UnalignedRegion,
    EmptyRegion,
    DestinationOverflow,
    ArgumentOutsideData,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunError<E> {
    Prom(gp100_vbios_devinit::Error),
    WrongPost,
    BadPlan(PlanError),
    Transport { phase: Phase, error: E },
    Timeout { phase: Phase, polls: u32 },
}

/// Semantic Falcon operations required by the Nouveau v6.8 GM200 path.
/// A future live adapter must be reviewed separately; none is provided here.
pub trait Transport {
    type Error;

    fn phase(&mut self, phase: Phase);
    fn reset_pmu(&mut self) -> Result<(), Self::Error>;
    fn write_imem_word(
        &mut self,
        destination: u32,
        word: u32,
        secure: bool,
    ) -> Result<(), Self::Error>;
    fn write_dmem_word(&mut self, destination: u32, word: u32) -> Result<(), Self::Error>;
    fn read_dmem_word(&mut self, address: u32) -> Result<u32, Self::Error>;
    fn write_devinit_status(&mut self, value: u32) -> Result<(), Self::Error>;
    fn read_devinit_status(&mut self) -> Result<u32, Self::Error>;
    fn execute(&mut self, entry: u32) -> Result<(), Self::Error>;
    fn wait_one_ms(&mut self) -> Result<(), Self::Error>;
}

fn validate_region(region: Region<'_>) -> Result<(), PlanError> {
    if region.bytes.is_empty() {
        return Err(PlanError::EmptyRegion);
    }
    if region.bytes.len() & 3 != 0 || region.logical & 3 != 0 || region.physical & 3 != 0 {
        return Err(PlanError::UnalignedRegion);
    }
    Ok(())
}

fn validate_app(app: PmuApplication<'_>, expected: u8) -> Result<(), PlanError> {
    if app.app_type != expected || app.target != PMU_TARGET {
        return Err(PlanError::WrongApplication);
    }
    validate_region(app.boot)?;
    validate_region(app.code)?;
    validate_region(app.data)?;
    for (destination, len) in [
        (app.boot_destination, app.boot.bytes.len()),
        (app.code_destination, app.code.bytes.len()),
        (app.data_destination, app.data.bytes.len()),
    ] {
        if destination & 3 != 0 || destination.checked_add(len as u32).is_none() {
            return Err(PlanError::DestinationOverflow);
        }
    }
    let data_end = app
        .data_destination
        .checked_add(app.data.bytes.len() as u32)
        .ok_or(PlanError::DestinationOverflow)?;
    let args_end = app
        .args
        .checked_add(12)
        .ok_or(PlanError::DestinationOverflow)?;
    if app.args < app.data_destination || args_end > data_end || app.args & 3 != 0 {
        return Err(PlanError::ArgumentOutsideData);
    }
    Ok(())
}

fn validate(plan: &LoadPlan<'_>) -> Result<(), PlanError> {
    validate_app(plan.devinit, DEVINIT_TYPE)?;
    validate_app(plan.pre_os, PRE_OS_TYPE)?;
    validate_upload(plan.tables, plan.tables_upload)?;
    validate_upload(plan.scripts, plan.scripts_upload)?;
    Ok(())
}

fn validate_upload(exact: Region<'_>, upload: Region<'_>) -> Result<(), PlanError> {
    let mut prefix_matches = upload.bytes.len() >= exact.bytes.len();
    let mut index = 0;
    while prefix_matches && index < exact.bytes.len() {
        prefix_matches = upload.bytes[index] == exact.bytes[index];
        index += 1;
    }
    if upload.bytes.is_empty()
        || upload.bytes.len() & 3 != 0
        || upload.logical != exact.logical
        || upload.physical != exact.physical
        || upload.bytes.len() != (exact.bytes.len() + 3) & !3
        || !prefix_matches
    {
        return Err(PlanError::DestinationOverflow);
    }
    Ok(())
}

fn word(bytes: &[u8], offset: usize) -> u32 {
    let mut value = 0u32;
    let mut byte = 0;
    while byte < 4 {
        if let Some(current) = bytes.get(offset + byte) {
            value |= u32::from(*current) << (byte * 8);
        }
        byte += 1;
    }
    value
}

#[inline(never)]
fn load_imem<T: Transport>(
    transport: &mut T,
    phase: Phase,
    destination: u32,
    bytes: &[u8],
    secure: bool,
) -> Result<(), RunError<T::Error>> {
    // `pmu_code` pads each image to the next 0x100-byte port boundary.
    let padded = bytes
        .len()
        .checked_add(0xff)
        .map(|v| v & !0xff)
        .ok_or(RunError::BadPlan(PlanError::DestinationOverflow))?;
    for offset in (0..padded).step_by(4) {
        let address = destination
            .checked_add(offset as u32)
            .ok_or(RunError::BadPlan(PlanError::DestinationOverflow))?;
        transport
            .write_imem_word(address, word(bytes, offset), secure)
            .map_err(|error| RunError::Transport { phase, error })?;
    }
    Ok(())
}

#[inline(never)]
fn load_dmem<T: Transport>(
    transport: &mut T,
    phase: Phase,
    destination: u32,
    bytes: &[u8],
) -> Result<(), RunError<T::Error>> {
    for offset in (0..bytes.len()).step_by(4) {
        let address = destination
            .checked_add(offset as u32)
            .ok_or(RunError::BadPlan(PlanError::DestinationOverflow))?;
        transport
            .write_dmem_word(address, word(bytes, offset))
            .map_err(|error| RunError::Transport { phase, error })?;
    }
    Ok(())
}

#[inline(never)]
fn load_app<T: Transport>(
    transport: &mut T,
    phase: Phase,
    app: PmuApplication<'_>,
) -> Result<(), RunError<T::Error>> {
    load_imem(
        transport,
        phase,
        app.boot_destination,
        app.boot.bytes,
        false,
    )?;
    load_imem(transport, phase, app.code_destination, app.code.bytes, true)?;
    load_dmem(transport, phase, app.data_destination, app.data.bytes)
}

fn argument_destination<T: Transport>(
    transport: &mut T,
    app: PmuApplication<'_>,
    field: u32,
) -> Result<u32, RunError<T::Error>> {
    let phase = Phase::DevinitArguments;
    let base = transport
        .read_dmem_word(app.args + 8)
        .map_err(|error| RunError::Transport { phase, error })?;
    let address = base
        .checked_add(field)
        .ok_or(RunError::BadPlan(PlanError::DestinationOverflow))?;
    let destination = transport
        .read_dmem_word(address)
        .map_err(|error| RunError::Transport { phase, error })?;
    if destination & 3 != 0 {
        return Err(RunError::BadPlan(PlanError::UnalignedRegion));
    }
    Ok(destination)
}

#[inline(never)]
fn run_devinit<T: Transport>(
    transport: &mut T,
    plan: &gp100_vbios_devinit::LoadPlan<'_>,
) -> Result<(), RunError<T::Error>> {
    transport.phase(Phase::DevinitReset);
    transport.reset_pmu().map_err(|error| RunError::Transport {
        phase: Phase::DevinitReset,
        error,
    })?;
    transport.phase(Phase::DevinitLoad);
    load_app(transport, Phase::DevinitLoad, plan.devinit)?;

    transport.phase(Phase::DevinitArguments);
    let tables = argument_destination(transport, plan.devinit, 0x08)?;
    load_dmem(
        transport,
        Phase::DevinitArguments,
        tables,
        plan.tables_upload.bytes,
    )?;
    let scripts = argument_destination(transport, plan.devinit, 0x10)?;
    load_dmem(
        transport,
        Phase::DevinitArguments,
        scripts,
        plan.scripts_upload.bytes,
    )?;

    transport.phase(Phase::DevinitExecute);
    transport
        .write_devinit_status(DEVINIT_REQUEST)
        .map_err(|error| RunError::Transport {
            phase: Phase::DevinitExecute,
            error,
        })?;
    transport
        .execute(plan.devinit.entry)
        .map_err(|error| RunError::Transport {
            phase: Phase::DevinitExecute,
            error,
        })?;

    transport.phase(Phase::DevinitWait);
    let mut polls = 0;
    loop {
        polls += 1;
        let status = transport
            .read_devinit_status()
            .map_err(|error| RunError::Transport {
                phase: Phase::DevinitWait,
                error,
            })?;
        if status & DEVINIT_DONE != 0 {
            break;
        }
        if polls > NOUVEAU_TIMEOUT_MS {
            return Err(RunError::Timeout {
                phase: Phase::DevinitWait,
                polls,
            });
        }
        transport
            .wait_one_ms()
            .map_err(|error| RunError::Transport {
                phase: Phase::DevinitWait,
                error,
            })?;
    }

    Ok(())
}

#[inline(never)]
fn run_pre_os<T: Transport>(
    transport: &mut T,
    plan: &gp100_vbios_devinit::LoadPlan<'_>,
) -> Result<(), RunError<T::Error>> {
    transport.phase(Phase::PreOsReset);
    transport.reset_pmu().map_err(|error| RunError::Transport {
        phase: Phase::PreOsReset,
        error,
    })?;
    transport.phase(Phase::PreOsLoad);
    load_app(transport, Phase::PreOsLoad, plan.pre_os)?;
    transport.phase(Phase::PreOsExecute);
    transport
        .execute(plan.pre_os.entry)
        .map_err(|error| RunError::Transport {
            phase: Phase::PreOsExecute,
            error,
        })?;
    transport.phase(Phase::Complete);
    Ok(())
}

#[inline(never)]
pub fn run<T: Transport>(
    rom: &[u8],
    post: PostState,
    transport: &mut T,
) -> Result<(), RunError<T::Error>> {
    transport.phase(Phase::Validate);
    if post != PostState::Required {
        return Err(RunError::WrongPost);
    }
    let mut plan = gp100_vbios_devinit::empty_plan(rom);
    gp100_vbios_devinit::parse_into(rom, &mut plan).map_err(RunError::Prom)?;
    validate(&plan).map_err(RunError::BadPlan)?;
    run_devinit(transport, &plan)?;
    run_pre_os(transport, &plan)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    #[derive(Default)]
    struct Mock {
        phases: Vec<Phase>,
        resets: u32,
        executions: Vec<u32>,
        status_reads: u32,
        waits: u32,
        done_after: Option<u32>,
        dmem: Vec<(u32, u32)>,
    }

    impl Transport for Mock {
        type Error = ();
        fn phase(&mut self, phase: Phase) {
            self.phases.push(phase);
        }
        fn reset_pmu(&mut self) -> Result<(), ()> {
            self.resets += 1;
            Ok(())
        }
        fn write_imem_word(&mut self, _: u32, _: u32, _: bool) -> Result<(), ()> {
            Ok(())
        }
        fn write_dmem_word(&mut self, at: u32, value: u32) -> Result<(), ()> {
            if let Some(slot) = self.dmem.iter_mut().find(|slot| slot.0 == at) {
                slot.1 = value;
            } else {
                self.dmem.push((at, value));
            }
            Ok(())
        }
        fn read_dmem_word(&mut self, at: u32) -> Result<u32, ()> {
            Ok(self
                .dmem
                .iter()
                .find(|slot| slot.0 == at)
                .map(|slot| slot.1)
                .unwrap_or(match at {
                    0x54 => 0x100,
                    0x108 => 0x200,
                    0x110 => 0x300,
                    _ => 0,
                }))
        }
        fn write_devinit_status(&mut self, _: u32) -> Result<(), ()> {
            Ok(())
        }
        fn read_devinit_status(&mut self) -> Result<u32, ()> {
            self.status_reads += 1;
            Ok(if self.done_after.is_some_and(|n| self.status_reads >= n) {
                DEVINIT_DONE
            } else {
                0
            })
        }
        fn execute(&mut self, entry: u32) -> Result<(), ()> {
            self.executions.push(entry);
            Ok(())
        }
        fn wait_one_ms(&mut self) -> Result<(), ()> {
            self.waits += 1;
            Ok(())
        }
    }

    fn fixture() -> [u8; 0x1000] {
        // Keep the synthetic PROM local to this module so invalid-PROM tests exercise `run`.
        let mut b = [0u8; 0x1000];
        fn p16(b: &mut [u8], a: usize, v: u16) {
            b[a..a + 2].copy_from_slice(&v.to_le_bytes());
        }
        fn p32(b: &mut [u8], a: usize, v: u32) {
            b[a..a + 4].copy_from_slice(&v.to_le_bytes());
        }
        for (at, len, kind, last) in [(0, 0x400, 0, false), (0x400, 0x200, 3, true)] {
            b[at..at + 2].copy_from_slice(b"\x55\xaa");
            p16(&mut b, at + 0x18, 0x40);
            b[at + 0x40..at + 0x44].copy_from_slice(b"PCIR");
            p16(&mut b, at + 0x44, 0x10de);
            p16(&mut b, at + 0x46, 0x15f8);
            p16(&mut b, at + 0x4a, 0x16);
            p16(&mut b, at + 0x50, (len / 512) as u16);
            b[at + 0x54] = kind;
            b[at + 0x55] = if last { 0x80 } else { 0 };
        }
        let bit = 0x100;
        b[bit..bit + 6].copy_from_slice(b"\xff\xb8BIT\x00");
        b[bit + 8..bit + 11].copy_from_slice(&[12, 6, 2]);
        b[bit + 12..bit + 14].copy_from_slice(b"p\x02");
        p16(&mut b, bit + 14, 4);
        p16(&mut b, bit + 16, 0x180);
        b[bit + 18..bit + 20].copy_from_slice(b"I\x01");
        p16(&mut b, bit + 20, 0x1c);
        p16(&mut b, bit + 22, 0x1a0);
        p32(&mut b, 0x180, 0x400);
        p16(&mut b, 0x1b4, 0x700);
        p16(&mut b, 0x1b6, 8);
        p16(&mut b, 0x1b8, 0x708);
        p16(&mut b, 0x1ba, 8);
        b[0x600..0x604].copy_from_slice(&[1, 4, 6, 2]);
        for (entry, typ, logical, fill) in [
            (0x604usize, 1u8, 0x480u32, 0x11u8),
            (0x60ausize, 4u8, 0x580u32, 0x22u8),
        ] {
            b[entry] = typ;
            b[entry + 1] = 1;
            p32(&mut b, entry + 2, logical);
            let p = logical as usize + 0x200;
            p32(&mut b, p, 0xc0);
            p32(&mut b, p + 8, 0x10);
            p32(&mut b, p + 0xc, 0x4c);
            p32(&mut b, p + 0x1c, 0x20);
            p32(&mut b, p + 0x20, 0x20);
            p32(&mut b, p + 0x24, 0x40);
            p32(&mut b, p + 0x28, 0);
            p32(&mut b, p + 0x2c, 0x80);
            b[p + 0x30..p + 0xf0].fill(fill);
        }
        b[0x900..0x908].copy_from_slice(b"TABLE123");
        b[0x908..0x910].copy_from_slice(b"SCRIPT12");
        b
    }

    #[test]
    fn executes_nouveau_order_with_bounded_test_transport() {
        let rom = fixture();
        let mut t = Mock {
            done_after: Some(3),
            ..Mock::default()
        };
        run(&rom, PostState::Required, &mut t).unwrap();
        assert_eq!(t.resets, 2);
        assert_eq!(t.executions, [0x10, 0x10]);
        assert_eq!(t.status_reads, 3);
        assert_eq!(t.waits, 2);
        assert_eq!(
            t.phases,
            [
                Phase::Validate,
                Phase::DevinitReset,
                Phase::DevinitLoad,
                Phase::DevinitArguments,
                Phase::DevinitExecute,
                Phase::DevinitWait,
                Phase::PreOsReset,
                Phase::PreOsLoad,
                Phase::PreOsExecute,
                Phase::Complete
            ]
        );
    }

    #[test]
    fn rejects_wrong_prom_before_reset() {
        let mut rom = fixture();
        rom[0x46] = 0xff;
        let mut t = Mock::default();
        assert!(matches!(
            run(&rom, PostState::Required, &mut t),
            Err(RunError::Prom(_))
        ));
        assert_eq!(t.resets, 0);
    }

    #[test]
    fn timeout_stops_before_pre_os() {
        let rom = fixture();
        let mut t = Mock::default();
        assert_eq!(
            run(&rom, PostState::Required, &mut t),
            Err(RunError::Timeout {
                phase: Phase::DevinitWait,
                polls: 2001
            })
        );
        assert_eq!(t.resets, 1);
        assert_eq!(t.executions, [0x10]);
    }

    #[test]
    fn rejects_unverified_post_before_parse_or_transport() {
        let mut t = Mock::default();
        assert_eq!(
            run(&[], PostState::NotRequiredOrUnknown, &mut t),
            Err(RunError::WrongPost)
        );
        assert_eq!(t.phases, [Phase::Validate]);
        assert_eq!(t.resets, 0);
    }
}
