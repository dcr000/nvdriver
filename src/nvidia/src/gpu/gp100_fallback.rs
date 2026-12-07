//! Why the GP100 signed runtime was not taken. `try_gp100_signed_runtime` (kernel
//! `adapter_start.rs`) returns to the legacy Pascal path in a few cases; on that path FECS and
//! GPCCS never start and CUDA work hangs later. Each case gets its own bring-up note and one
//! kernel warning per device and bind (`nv_rs_gp100_runtime_fallback_log` in `gpu_owner.c`), so
//! the reason is in dmesg. Pure data and decisions; the kernel supplies the firmware probe.

/// Bring-up notes `0x4c47_0303..0x4c47_0306`, next to the GP100 path's ACR notes
/// (`gm200_acr.rs` `note`, `0x4c47_0300..0x4c47_0302`).
pub mod note {
    /// The first open did not run on the GPU's runtime thread; value 0.
    pub const NOT_RUNTIME_THREAD: u32 = 0x4c47_0303;
    /// Usable VRAM too small for the WPR shadow above the legacy window floor; value the usable
    /// VRAM in MiB.
    pub const VRAM_TOO_SMALL: u32 = 0x4c47_0304;
    /// A GR netlist file of nvidia/gp100 missing (`gp100_gr::NonContextInit::request` -2);
    /// value [`Survey::note_value`].
    pub const GR_FIRMWARE_MISSING: u32 = 0x4c47_0305;
    /// A FECS/GPCCS or ACR file of nvidia/gp100 missing (`prepare_gm200` -2); value
    /// [`Survey::note_value`].
    pub const ACR_FIRMWARE_MISSING: u32 = 0x4c47_0306;
}

/// Values of the legacy bring-up stage note (`0x4c47_0002`, kernel `adapter_start.rs`) once the
/// legacy runtime serves clients.
pub mod stage {
    /// The runtime is up.
    pub const RUNTIME_UP: u32 = 3;
    /// GP100 on the legacy Pascal path after a fallback: clients are let in, but FECS/GPCCS never
    /// started and CUDA work hangs. Not 3, so a fallen-back start never reads as a runtime up.
    pub const GP100_LEGACY_FALLBACK: u32 = 0x0bad_0003;
}

/// The stage note value for a legacy runtime that is up; `gp100` is true when the chip is a
/// GP100, which reaches the legacy runtime only after a fallback from its signed runtime.
pub const fn legacy_runtime_up_stage(gp100: bool) -> u32 {
    if gp100 {
        stage::GP100_LEGACY_FALLBACK
    } else {
        stage::RUNTIME_UP
    }
}

/// `reason` of `nv_rs_gp100_runtime_fallback_log` for the warning that the legacy runtime is up
/// on a GP100 after a fallback (not a [`Fallback`]; its own bit in the "already warned" mask).
pub const LEGACY_UP_LOG_REASON: u32 = 5;
/// "Already warned" bit of [`LEGACY_UP_LOG_REASON`].
pub const LEGACY_UP_BIT: u32 = 1 << LEGACY_UP_LOG_REASON;

/// One reason per silent exit. The discriminant is the `reason` argument of
/// `nv_rs_gp100_runtime_fallback_log`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Fallback {
    NotRuntimeThread = 1,
    VramTooSmall = 2,
    GrFirmwareMissing = 3,
    AcrFirmwareMissing = 4,
}

impl Fallback {
    pub const ALL: [Self; 4] = [
        Self::NotRuntimeThread,
        Self::VramTooSmall,
        Self::GrFirmwareMissing,
        Self::AcrFirmwareMissing,
    ];

    pub const fn note(self) -> u32 {
        match self {
            Self::NotRuntimeThread => note::NOT_RUNTIME_THREAD,
            Self::VramTooSmall => note::VRAM_TOO_SMALL,
            Self::GrFirmwareMissing => note::GR_FIRMWARE_MISSING,
            Self::AcrFirmwareMissing => note::ACR_FIRMWARE_MISSING,
        }
    }

    /// Bit in the per-device "already warned" mask.
    pub const fn bit(self) -> u32 {
        1 << self as u32
    }

    /// The missing-firmware reasons, for an errno of -2 (ENOENT) from the step that requested
    /// the files; `None` for any other errno, which stays a hard failure.
    pub const fn for_missing_firmware(gr: bool, errno: i32) -> Option<Self> {
        if errno != -2 {
            return None;
        }
        Some(if gr {
            Self::GrFirmwareMissing
        } else {
            Self::AcrFirmwareMissing
        })
    }
}

/// The linux-firmware directory the GP100 runtime reads.
pub const FIRMWARE_DIR: &[u8] = b"nvidia/gp100\0";

/// Every nvidia/gp100 file the runtime requests, NUL-terminated, in request order: the GR
/// netlists (`gp100_gr`), FECS and GPCCS (`compose_wpr`), then the ACR pair (`prepare_gm200`).
pub const FIRMWARE: [&[u8]; 15] = [
    b"nvidia/gp100/gr/sw_nonctx.bin\0",
    b"nvidia/gp100/gr/sw_ctx.bin\0",
    b"nvidia/gp100/gr/sw_bundle_init.bin\0",
    b"nvidia/gp100/gr/sw_method_init.bin\0",
    b"nvidia/gp100/gr/fecs_bl.bin\0",
    b"nvidia/gp100/gr/fecs_inst.bin\0",
    b"nvidia/gp100/gr/fecs_data.bin\0",
    b"nvidia/gp100/gr/fecs_sig.bin\0",
    b"nvidia/gp100/gr/gpccs_bl.bin\0",
    b"nvidia/gp100/gr/gpccs_inst.bin\0",
    b"nvidia/gp100/gr/gpccs_data.bin\0",
    b"nvidia/gp100/gr/gpccs_sig.bin\0",
    b"nvidia/gp100/acr/bl.bin\0",
    b"nvidia/gp100/acr/ucode_load.bin\0",
    b"nvidia/gp100/acr/ucode_unload.bin\0",
];

/// Indices into [`FIRMWARE`] of the FECS and GPCCS bootloaders. In linux-firmware these two are
/// links into nvidia/gm200/gr/, so they are missing whenever nvidia/gm200 is not installed.
pub const BOOTLOADERS: [usize; 2] = [4, 8];

/// Which of [`FIRMWARE`] a probe found missing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Survey {
    /// Index into [`FIRMWARE`] of the first missing file.
    pub first: Option<usize>,
    /// Number of missing files.
    pub missing: u32,
    /// Missing bootloaders: bit 0 fecs_bl.bin, bit 1 gpccs_bl.bin ([`BOOTLOADERS`]).
    pub bootloaders: u32,
}

impl Survey {
    /// Probe every file; `probe` returns the request errno (0 present). Only -2 (ENOENT) counts
    /// as missing; any other error cannot tell and counts as present.
    pub fn run(mut probe: impl FnMut(&'static [u8]) -> i32) -> Self {
        let mut survey = Self {
            first: None,
            missing: 0,
            bootloaders: 0,
        };
        for (index, name) in FIRMWARE.iter().enumerate() {
            if probe(name) == -2 {
                survey.missing += 1;
                survey.first.get_or_insert(index);
                if let Some(bit) = BOOTLOADERS.iter().position(|&bl| bl == index) {
                    survey.bootloaders |= 1 << bit;
                }
            }
        }
        survey
    }

    /// Third number of `nv_rs_gp100_runtime_fallback_log` for the firmware reasons: bit 0 the
    /// directory is missing or empty, bits 1 and 2 [`Survey::bootloaders`].
    pub const fn log_flags(&self) -> u32 {
        self.directory_missing() as u32 | self.bootloaders << 1
    }

    /// No file of the set was found: the directory is missing or empty.
    pub const fn directory_missing(&self) -> bool {
        self.missing as usize == FIRMWARE.len()
    }

    /// The first missing file, NUL-terminated.
    pub fn first_name(&self) -> Option<&'static [u8]> {
        self.first.map(|index| FIRMWARE[index])
    }

    /// Note value: `missing << 8 | (first index + 1)`, 0 in the low byte when no file was found
    /// missing at probe time.
    pub fn note_value(&self) -> u32 {
        self.missing << 8 | self.first.map_or(0, |index| index as u32 + 1)
    }
}

#[cfg(test)]
#[path = "gp100_fallback_tests.rs"]
mod tests;
