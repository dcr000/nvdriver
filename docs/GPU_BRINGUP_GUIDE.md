# GPU Bring-Up & Hardware Testing Guide

This guide explains how contributors can safely test `nvdriver` on new NVIDIA GPU families (Maxwell through Blackwell), capture actionable diagnostic reports, and follow the REA-first parity workflow.

---

## 1. Bricking Risk & Hardware Safety

- **No permanent bricking risk:** `nvdriver` **never** flashes VBIOS, InfoROM, SPI ROM, or fuses. All register writes are volatile and cleared on power cycle.
- **Worst-case failure mode:** On untested silicon, a bug in engine bring-up or GSP-RM boot can cause a GPU hang, a host kernel oops, or leave the card in a state where stock `nvidia.ko` requires a reboot / power cycle to re-initialize.
- **Golden rules for safe testing:**
  1. **Prefer a disposable VFIO QEMU/KVM VM** (`tools/vm/run_vfio_guest.py`) whenever your host has IOMMU enabled. A guest panic exits cleanly without tainting or rebooting your host kernel, and a guest hang is bounded by the runner's default 90-second wall-clock timeout (configurable with `--timeout <seconds>`).
  2. **Never reset a GPU via sysfs** (`.../reset`, `.../remove` + rescan, or `setpci` bridge resets) on a host where stock `nvidia.ko` may be reloaded — many boards cannot recover without a full power cycle.
  3. **Stop all GPU services before unbinding stock `nvidia.ko`:** Ensure no display manager, `nvidia-persistenced`, container, or compute process holds `/dev/nvidia*` open before unbinding. On a live swap where stock `nvidia.ko` remains installed on disk, run `sudo udevadm settle --timeout=10 && sudo udevadm control --stop-exec-queue` before `rmmod nvidia` (draining any in-flight workers before freezing the queue) (and `sudo udevadm control --start-exec-queue` after reverting — **and also after any failed or aborted swap step**, since the queue is system-wide and events for unrelated devices stay queued until it restarts) so udev's PCI modalias rule does not immediately re-load stock `nvidia` before `insmod nvidia_rs.ko` (`nvidia_rs` intentionally ships no PCI modalias).
  4. **Use short timeouts on every `/dev/nvidia*` command and treat a hang as a stop signal:** Run `timeout 15 nvidia-smi` / `timeout 15 ./probe` to bound userspace stalls. **Warning:** a process blocked in kernel uninterruptible sleep (`D` state) cannot respond to `timeout` signals until the kernel wait wakes, so `timeout` does **not** protect against a wedged driver open; if a command hangs, stop immediately and do not open `/dev/nvidia*` again.
  5. **Keep an SSH / root console open** and pass `pci_target=<bdf>` to bind only the single GPU under test.

---

## 2. Driver Versions, ABI & Firmware

| Branch / Component | Status in `nvdriver` | Notes |
|---|---|---|
| **`580.178.04`** | **Primary parity baseline** | Default target for Pre-GSP (`GM10x`–`GV100`), GSP-RM (`TU10x`–`GB20x`), `nvidia-uvm` bridge, and `nvidia-modeset` bridge. |
| **Other `580.x` (e.g. `580.196.07`)** | Supported via `driver_version=<ver>` | Pass `driver_version=580.196.07` so userspace `libcuda.so` / `libnvidia-ml.so` version checks match. Bridge CRCs require matching stock `.ko` modules on the host. |
| **`620.73.04` / `620.70.06`** | GSP / `STOCK_ABI` support | `Makefile` auto-detects `STOCK_ABI` from `modinfo -F version nvidia`; see [docs/KERNEL_COMPAT.md](KERNEL_COMPAT.md). |

### Extracting Firmware Blobs

- **Pre-GSP (Maxwell / Pascal / Volta):** Extract the signed firmware pack from your installed `580.178.04` package into `/lib/firmware/nvidia-rs/580.178.04/` (or run `./install.sh`, which handles extraction automatically):
  ```bash
  python3 tools/extract_gv100_firmware.py --help
  # Example (Volta GV100; use --family gm20x|gp100|gp10x|all for Maxwell/Pascal):
  sudo python3 tools/extract_gv100_firmware.py --family gv100 --out /lib/firmware/nvidia-rs/580.178.04/gv100.fw
  ```
- **GSP-RM (Turing / Ampere / Hopper / Ada / Blackwell):** Stage the matching `580.178.04` `gsp_*.bin` under `/lib/firmware/nvidia/580.178.04/` (and extract RISC-V boot ucode if needed via `python3 tools/extract_gsp_boot_ucode.py --help`), then boot with `gsp_abi=580`.

---

## 3. Step 1 — Run Offline Validation First

Before touching any physical GPU or loading any kernel module on the host, verify that the tree builds cleanly and passes all offline checks and software QEMU EDU guest tests:

```bash
# Strictly offline checks (no host module load, no physical GPU access):
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
python3 tests/kernel-module-gate/test_gate_cases.py
python3 tests/kernel-module-gate/test_kernel_archive.py
make modules
make -C src/nvidia audit-codegen
python3 tools/check_native_codegen.py

# Build and run the software QEMU EDU guest checks (no GPU passthrough):
sh tools/vm/build_guest_test.sh
sh tools/vm/build_initramfs.sh
python3 tools/vm/run_guest.py
python3 tools/vm/run_guest.py --iommu
python3 tests/vm/test_result_gate.py
```

> [!IMPORTANT]
> Before any hardware run (Step 2 or Step 3), run the full 36/36 validation gate on a quiet tree (`sh tools/validate_all.sh`, which runs all offline checks, component suites, software QEMU EDU guests, and the empty-`pci_target` live control check via `sudo -n python3 tools/run_live_control.py`). Use the strictly offline commands above only while iterating locally before you are ready to run the full gate.

Key kernel-module hygiene invariants enforced automatically by `tools/check_kernel_module.py`:
- **0** unsupported GOT relocations (`R_X86_64_GOTPCREL`)
- **0** calls to `memcpy` / `memset` / `memmove` in Rust objects
- **0** SIMD / x87 / FPU register usage
- Fixed function stack frames **<= 1,024 bytes**
- Full kernel hardening compatibility (retpoline, rethunk, SLS, IBT, `CONFIG_CALL_PADDING`)

---

## 4. Step 2 — Disposable VFIO QEMU/KVM Testing (Recommended)

### Prerequisites
1. Enable IOMMU in kernel cmdline (`intel_iommu=on iommu=pt` on Intel, `amd_iommu=on iommu=pt` on AMD) and reboot.
2. Verify your GPU's PCI BDF and IOMMU group:
   ```bash
   lspci -nnD | grep -i nvidia
   ls -la /sys/bus/pci/devices/0000:01:00.0/iommu_group/devices/
   ```
   Single-function server cards (V100/P100/P40) have only `.0`; consumer cards (Turing–Blackwell) typically share the group with sibling functions on the same slot (`.1` HDA audio, `.2` USB-C, `.3` UCSI).
3. Stop any process holding `/dev/nvidia*` open (`lsof /dev/nvidia*` or `fuser -v /dev/nvidia*`).

### Run Inside a Disposable VM

> [!IMPORTANT]
> `tools/vm/run_vfio_guest.py`'s `ensure_vfio_bound()` accepts **single-device IOMMU groups** (typical for server cards such as V100/P100/P40) and also consumer multi-function GPU groups (`.0` GPU + `.1` HDA audio + `.2` USB-C + `.3` UCSI), provided every member of the group sits on the same PCI slot (`domain:bus:slot`). It binds all same-slot members to `vfio-pci` itself; only a group containing an *unrelated* PCI device (a different slot) is refused — in that case move the unrelated devices to their own group or use a manual QEMU invocation instead.

```bash
# Example: Volta / Pascal headless card (single-device IOMMU group)
python3 tools/vm/run_vfio_guest.py \
  --bdf 0000:b3:00.0 \
  --cmd 'timeout 15 nvidia-smi -q > /tmp/smi.txt; s=$?; head -n 60 /tmp/smi.txt; [ "$s" -eq 0 ]'

# Example: Turing card in an isolated single-device IOMMU group (sm_70 cubin is valid on Volta/Turing;
# for Ampere/Ada/Blackwell, compile and pass a cubin targeting your GPU's compute capability, e.g. sm_86/sm_89)
python3 tools/vm/run_vfio_guest.py \
  --bdf 0000:01:00.0 \
  --modparams 'gsp_abi=580' \
  --cmd 'timeout 15 nvidia-smi && timeout 15 /repo/target/hardware-hello/cuda-parity-suite /repo/target/hardware-hello/native_hello.sm70.cubin "$GPU_BDF"'
```

Logs and structured JSON results are saved automatically under `reports/vfio-guest-<bdf_underscored>-rust.{log,json}` (with `:` and `.` replaced by `_`, e.g. `reports/vfio-guest-0000_b3_00_0-rust.{log,json}`).

---

## 5. Step 3 — Bare-Metal Staged Bring-Up (`BRINGUP=0..9`)

When testing directly on bare metal (or inside a VM to isolate which boot stage fails), start conservatively and increase one stage at a time:

| Parameter | Behavior |
|---|---|
| `bringup=0 runtime_engines=0` | Software-only gate — zero hardware register writes. |
| `bringup=1..3` | `MC` engine enable, `PTIMER` init, pre-stage engine reset. |
| `bringup=4` | `BAR2` page-table & instance-block setup. |
| `bringup=5` | `NVDEC` HS Falcon run + reset. |
| `bringup=6` | `PFIFO` host load + unload. |
| `bringup=7` | `PGRAPH` InitLocked / StateLoad / StateUnload with BAR2 bound. |
| `bringup=8` | `OBJACR` Load / Unload on SEC2 / PMU. |
| `bringup=9` | Full LS PMU / SEC2 / FECS / GPCCS + golden GR context + reverse-order unload. |
| `runtime_engines=1` | Full bring-up + persistent runtime engines for `nvidia-smi` / CUDA / UVM. |

> [!NOTE]
> Per-stage behavior is architecture-dependent. The stages above are implemented on the
> non-legacy pre-GSP path (`run_first_open_stages`), i.e. Volta `GV100`. Maxwell/Pascal
> GPUs take `boot_maxwell_pascal_pre_gsp`. Its `bringup=0 runtime_engines=0` path enables
> PCI bus mastering and then stops at the gate (so `bringup=0` is not a zero-write stage on
> those chips), and **any** `bringup>=1` runs the same pre-GSP sequence (firmware pack →
> ACR → FECS golden-context size → STAGE 2). On those chips `bringup=2..9` adds no extra
> steps, so a successful `bringup=1` run completes the legacy sequence. Note that `STAGE 2`
> does not confirm ACR execution (the sequence continues without ACR when the firmware pack
> is missing, when the HS Falcon ACR run fails, and on GM107/GM108). `runtime_engines=1`
> (Stage 3b) adds the persistent runtime engines only when `bringup` is unset or `0`; any
> nonzero `bringup` disables runtime mode even with `runtime_engines=1`.

### Stage 3a — Staged Bring-Up (`bringup=0..9`, one stage at a time)

If the GPU was previously bound to `vfio-pci` (for example after running Step 2), release `vfio-pci` and clear its `driver_override` first so `nvidia_rs` can claim the device:

```bash
BDF=0000:01:00.0
if [ -e "/sys/bus/pci/drivers/vfio-pci/$BDF" ]; then
  echo "$BDF" | sudo tee /sys/bus/pci/drivers/vfio-pci/unbind >/dev/null
fi
echo "" | sudo tee "/sys/bus/pci/devices/$BDF/driver_override" >/dev/null
```

Then run each stage one at a time, starting at `bringup=0` and advancing through `bringup=9`. On the GV100 path, `bringup=0` is a software-only gate with zero hardware register writes; on Maxwell/Pascal, `bringup=0` enables PCI bus mastering before it stops.

> [!NOTE]
> On the GV100/pre-GSP path with `runtime_engines=0`, `finish_result` intentionally returns `-95` (`EOPNOTSUPP`) after tearing down a clean diagnostic stage (GSP-RM returns earlier from `boot_gsp_rm`). **However, `errno 95` alone does not prove success** because stage errors can also map to `-95`. Always treat any timeout or any errno other than `95` as an immediate failure, **and** verify the stage-specific `dmesg` diagnostics (`nvidia_rs` / `NVRM` / `bringup note`, confirming expected milestones and clean teardown with zero error statuses) before advancing to the next stage or loading `runtime_engines=1`.

```bash
set -eu
BDF=0000:01:00.0
STAGE=0  # advance 0 -> 1 -> ... -> 9 only after confirming stage diagnostics in dmesg

# Record the latest timestamped dmesg boundary before loading (scan backward so multiline
# messages cannot reset the boundary; abort if no timestamped kernel line is found)
DMESG_START_TS=$(sudo dmesg | python3 -c "
import re, sys
pat = re.compile(r'^\[\s*([0-9]+\.[0-9]+)\]')
for line in reversed(sys.stdin.read().splitlines()):
    m = pat.match(line)
    if m:
        print(m.group(1))
        sys.exit(0)
print('STOP: could not determine dmesg timestamp boundary', file=sys.stderr)
sys.exit(1)
")

# Show ALL kernel messages logged after DMESG_START_TS (including IOMMU/DMAR/AMD-Vi faults,
# kernel warnings/oopses, and driver milestones — not just filtered driver lines)
dmesg_since_start() {
  sudo dmesg | python3 -c "
import re, sys
start = float(sys.argv[1])
pat = re.compile(r'^\[\s*([0-9]+\.[0-9]+)\]')
emit = False
for line in sys.stdin:
    m = pat.match(line)
    if m:
        emit = float(m.group(1)) > start
    if emit:
        sys.stdout.write(line)
" "$DMESG_START_TS"
}

sudo insmod kernel-open/nvidia_rs.ko \
  "pci_target=$BDF" \
  driver_version=580.178.04 \
  "bringup=$STAGE" runtime_engines=0

# Trigger nv_rs_gpu_first_open() with a short timeout (with runtime_engines=0,
# insmod only registers the GPU; stages execute on first open of the device node).
# On GV100/pre-GSP with runtime_engines=0, errno 95 (EOPNOTSUPP) is returned on
# clean teardown, so accept errno 95 here ONLY to proceed to dmesg verification;
# treat timeouts and any other errno as an immediate STOP.
if ! sudo timeout 15 python3 -c "
import errno, os, sys
try:
    fd = os.open('/dev/nvidia-rs-$BDF', os.O_RDWR)
    os.close(fd)
    print('open returned 0')
except OSError as exc:
    if exc.errno == errno.EOPNOTSUPP:
        print('open returned EOPNOTSUPP (95): verify stage milestones in dmesg below before advancing')
    else:
        print(f'unexpected open error: errno={exc.errno} ({exc})', file=sys.stderr)
        sys.exit(1)
"; then
  echo "STOP: bringup=$STAGE first-open failed unexpectedly or timed out; inspect dmesg and report." >&2
  dmesg_since_start
  exit 1
fi

# Required: confirm bringup=$STAGE completed cleanly in THIS run's dmesg (no error status / fault)
# before advancing to STAGE+1 or Stage 3b.
dmesg_since_start

# Clean unload before advancing to the next stage
echo "$BDF" | sudo tee /sys/bus/pci/drivers/nvidia_rs/unbind >/dev/null
sudo rmmod nvidia_rs
```

### Stage 3b — Persistent Runtime Engines (Only After `bringup=0..9` All Succeed)

Run this stage in a root shell — `sudo bash`, which keeps your working directory
(`sudo -i` also works but drops you in /root, and every path below is relative to the repo):
the module operations need root. The block keeps the fd that starts the runtime worker open in
the same **process** that runs the checks, so the session cannot be closed out from under them.
That fd is the **RMAPI GPU session node** (`/dev/nvidia-rs-rmapi-gpu<minor>`), not the direct
GPU node: the direct node's open runs the first-open path under `misc_mtx` with no runtime
worker, and its park wait returns immediately (`kernel-open/nvidia/gpu_owner.c:550`,
`nv_rs_runtime_park_wait`), so it tears the engines down again before the open returns. The
block below resolves this GPU's minor from its own proc page (created at probe,
`rmapi_node.c:4395`) and opens the session node first; that open starts the runtime worker,
which parks with the engines live.

> [!IMPORTANT]
> On bare metal, hand the GPU over from the stock driver completely: after unbinding
> `0000:01:00.0`, unload `nvidia_uvm nvidia_drm nvidia_modeset nvidia` (`rmmod` them in that
> order) before `insmod`-ing `nvidia_rs.ko`. Those modules keep `/proc/driver/nvidia`
> registered, so `nvidia_rs` logs
> `nvidia_rs: /proc/driver/nvidia already exists; skipping procfs tree`, never creates the
> GPU proc page this stage reads for `Device Minor`, and the session node cannot be resolved.

```bash
# Strict mode: a failed insmod, a missing node, or a failed unbind must stop
# the stage here - without this the block falls through to the unbind/rmmod
# and can exit 0 without any check having passed.
set -euo pipefail
BDF=0000:01:00.0

# Every exit after a successful insmod leaves the module loaded and this GPU bound,
# and closing an fd is not a stop request — so a retry would fail at insmod. Print
# the cleanup for every failure path, not only the one at the end.
stage3b_fail() {
  echo "$1" >&2
  echo "  echo $BDF | tee /sys/bus/pci/drivers/nvidia_rs/unbind >/dev/null; rmmod nvidia_rs" >&2
  exit 1
}

insmod kernel-open/nvidia_rs.ko \
  "pci_target=$BDF" \
  driver_version=580.178.04 \
  runtime_engines=1

# PASS CONDITIONS for Stage 3b — all four must hold before advancing.
# Do NOT verify with `nvidia-smi` or `cuInit(0)`: this driver publishes no
# stock `/dev/nvidiactl`/`/dev/nvidia0` ABI (its device nodes are
# nvidia-rs-<bdf> / nvidia-rs-rmapi-ctl / -gpu<N> / -uvm, plus an
# nvidia-caps region and a 0600 diagnostic node nvidia-rsctl), so both
# tools fail on a healthy bring-up and their exit status carries no signal.

INFO="/proc/driver/nvidia/gpus/$BDF/information"
[ -r "$INFO" ] || stage3b_fail "cannot read $INFO"
# Resolve the target minor before any open; the proc page is created at probe
# (`rmapi_node.c:4395`). Do NOT open the direct GPU node here: its first-open
# path has no runtime worker and tears the engines down before the open returns.
MINOR=$(sed -n 's/^Device Minor:[[:space:]]*\([0-9]\+\)$/\1/p' "$INFO")
[ -n "$MINOR" ] || stage3b_fail "no readable Device Minor in $INFO"
SESSION="/dev/nvidia-rs-rmapi-gpu$MINOR"
[ -e "$SESSION" ] || { ls -l /dev/nvidia-rs-* >&2 || true; stage3b_fail "missing $SESSION for this GPU"; }

# The session open and checks 1-4 run in ONE timed helper. The fd must live in the
# process that runs the checks, and a stalled first open must not leave a root
# shell sitting in it. `timeout` bounds interruptible stalls only: a process
# blocked in an uninterruptible kernel wait (D state) is not woken by a signal,
# so a timeout here is a stop signal, not a rescue. Closing the fd later does
# not stop the runtime worker; a stop request does (see the note below).
if ! timeout 15 bash -euo pipefail -c '
  SESSION=$1; INFO=$2
  exec 9<"$SESSION"                        # 1) session open: the runtime worker starts and parks

  grep -q . "$INFO"                        # 2) the GPU proc page is populated
  cat "$INFO"

  # 3) the node held on fd 9 belongs to this GPU: the minor the proc page
  #    names now must match the one resolved before the open. A wildcard would
  #    pass when no session node exists at all (nullglob removes the pattern) or
  #    when the node belongs to another GPU.
  MINOR=$(sed -n "s/^Device Minor:[[:space:]]*\([0-9]\+\)$/\1/p" "$INFO")
  [ -n "$MINOR" ] || { echo "no readable Device Minor in $INFO" >&2; exit 1; }
  [ "$SESSION" = "/dev/nvidia-rs-rmapi-gpu$MINOR" ] || { echo "held $SESSION but proc page names minor $MINOR" >&2; exit 1; }

  # 4) the control and UVM nodes open WHILE the session fd is held
  for node in /dev/nvidia-rs-rmapi-ctl /dev/nvidia-rs-uvm; do
    true <"$node"
  done
' _ "$SESSION" "$INFO"; then
  stage3b_fail "STOP: Stage 3b checks failed or did not complete within the timeout; inspect dmesg and report."
fi

# The helper has exited and fd 9 is closed. Closing the session fd does not stop
# the runtime worker: it stays parked with the engines live until a stop request.
# The unbind below is that stop request (`nv_rs_rmapi_node_gpu_remove` ->
# `nv_rs_gpu_owner_runtime_stop`, `rmapi_node.c:4573`), and it is what makes the
# unload clean.

# Clean unload — keep this: it was already correct
echo "$BDF" | tee /sys/bus/pci/drivers/nvidia_rs/unbind >/dev/null
rmmod nvidia_rs
```

> **Do not add a stage number to this invocation.** With an explicit `bringup=N` where
> N > 0, `resolve_bringup_mode()` (`src/nvidia/kernel/adapter_start.rs`) silently forces
> runtime engines OFF regardless of the `runtime_engines=1` parameter — diagnostic staging
> always takes precedence over runtime mode. Stage 3b is passed with **no** `bringup=` at all;
> a well-meant `bringup=9` here turns this check into a staging run with no runtime to verify.

### Decoding Common `bringup note` & RM Control Logs
- `4c470001`..`4c470004`: Legacy Maxwell/Pascal pre-GSP bring-up stage milestones (firmware pack, ACR, FECS golden context size, runtime active).
- `4c4703e0`..`4c4703fd`: Tesla P100 (GP100) engine interrupts on the GPU's own MSI vector (`src/nvidia/kernel/gp100_events.rs`, codes in `src/nvidia/src/gpu/gp100_nonstall.rs` `note`, module parameter `gp100_events`). `3e0`..`3e5` at start (result, PMC masks, enables before); `3e8`..`3f0` at stop (interrupts, posts, slots seen, GR stall services, flags, stuck and foreign bits, enables after). `3f1`..`3f3` at stop count GR stall traps that arrived during the re-enable and were serviced again, times the stall bit was left masked, and times `MC_SERVICE_INTERRUPTS` (`0x20801702`) enabled it again; `3f2` or `3f3` above 0 means some CUDA waits ran to libcuda's 1 s timeout. `3f4` marks the first time the bit was left masked (bits 15:0 services so far, bit 16 RM API lock busy). Diagnostic, the first 64 of each per module load: `3f6` at every park (the `3f4` word) and `3f5` at every kick by `MC_SERVICE_INTERRUPTS` (milliseconds the bit stayed parked, 0 = no park time); each `3f5` is one CUDA wait that ran to libcuda's 1 s timeout. Diagnostic, any GPU, only above 500 ms (`kernel-open/nvidia/rmapi_node.c`, `uvm_node.c`; printed through the GPU's device, or as `nvidia_rs: bringup note` for the control file and UVM; value bits 23:0 milliseconds, bits 31:24 where): `3f7` an RM file release held the RM API lock (where 1 control file, 2 device file; 3 the page pool trim after the unlock), `3fa` right after a `3f7` of 1 or 2 the clients that release freed, `3f8` the UVM file release held the RM API and UVM locks (where 0), `3f9` an RM ioctl waited for the RM API lock (where = escape; the first 64 per module load). Diagnostic, the first 16 per module load, when the client free of an RM file release took 200 ms or more (`src/nvidia/kernel/rmapi_node.rs` `close_split_notes`; bits 31:24 id, bits 23:0 value, saturating): `3fb` milliseconds per step (1 GSP-RM client tracking, 2 the file's event and export purges, 3 the pending-free walk `build_free_order`, 4 the destructors, 5 the RUSD reconcile, 6 the rest of the RM API lock hold after the free, printed after `3f7`); `3fc` counts (1 objects destroyed, 2 resource table slots, 3 resources left, 4 DMA map records, 5 of them waiting for a confirmed unmap, 6 channel slots with retired ones, 7 channel group slots, 8 milliseconds of the slowest destructor, 9 and 10 objects of the two most common classes, 11 objects of classes beyond the first 16); `3fd` classes (8 of the slowest destructor, 9 and 10 the two most common).
- `4c470400`..`4c47040c`: Internal VRAM arena of the legacy Pascal runtime (`alloc_vram` in `src/nvidia/kernel/rmapi_engine.rs`, a bump allocator; on a 16 GiB P100 the 384 MiB `[fb - 512 MiB, WPR shadow)`). `4c470400`..`4c470406` are bytes. `4c470400`/`4c470401`: used/left each time the use crosses a new 8 MiB boundary; `4c470402`/`4c470403`/`4c470404`: used, left and failed allocations at engine teardown; `4c470405`: bytes of the first refused allocation, next to the kernel warning "internal video memory arena is full" (reload nvidia_rs); `4c470406`: bytes used at the end of the engine's activation, the fixed cost (USERD pool and its BAR1 tables, dummy page, runlist buffers), so `used` minus `4c470406` is what the GPU's clients added since. `4c470407`..`4c47040a` count 4 KiB pages of the free list for channel instance blocks and group method buffers (`nv_rs_core::mmu::arena_pages`): `0407` pages given back after a proven teardown (disabled, group preempt confirmed, runlist without the channel submitted and waited, unbound), `0408` pages handed out again (zeroed like a fresh page), `0409` pages kept out of use because the teardown could not prove that (a preempt or runlist wait that timed out, a stop that skipped the teardown); they stay lost until the next start as before, `040a` pages the list refused (full at 1024 pages, or not a page of this arena). Each of the four on its first event and every 256th, and all four at engine teardown. The list is emptied at every engine start and teardown. `4c47040c`: GR context buffers (one per channel group, several MiB) kept out of use because their group's teardown was not proven, so that the next group gets another buffer; count of this activation, first event and every 256th, and at engine teardown when not 0. `4c47040b` (Tesla P100 only, module parameter `gp100_vram_reserve` 1, 2 or 3; no note at 0): setting << 16 | reserved MiB at the start (whole MiB, rounded down: `00030072` at 3). `gp100_vram_reserve` sets how much of the top of VRAM the signed runtime keeps (nvidia-smi Reserved): 0 = 512 MiB, the layout from before the parameter; 1 = 192 MiB (arena 64 MiB right below the WPR shadow at fb - 128 MiB); 2 = 96 MiB (shadow at fb - 32 MiB, arena 64 MiB right below it); 3 = 114.75 MiB, NVIDIA's own figure on a Tesla P100 PCIe 16 GB (shadow as in 2, arena 82.75 MiB right below it; `cuDeviceTotalMem` 17059545088). The RM user heap always ends right below the arena (`nv_rs_core::mmu::vram::gp100_vram_layout`).
- `4c470430`..`4c470436`: Tesla P100 (10de:15f8) board power from its two INA3221 monitors (module parameter `gp100_pwr_sensor`, `src/nvidia/kernel/gp100_power.rs`, codes in `src/nvidia/src/gpu/gp100_power_sensor.rs` `note`). `0430` result: 0 polling, 1 probe done (mode 1), `0x1000 | stage << 8 | code` refused (stages 1 parameter, 2 board, 3 PMU plan, 4 VBIOS, 5 port not quiet, 6 sensor IDs/configuration/implausible value; the matching `GP100 power sensor` dmesg line says why), at teardown `0x2000 | why` when polling stopped early (bus error code: 3 unknown override bit, 4 controller busy, 5 a line low before START, 6 SDA would not go low, 7 clock held low, 8 arbitration lost, `0x1n` no ACK at byte n; 0x40 implausible value). `0431` port << 16 | sensor addresses (7-bit, normally `00024041`). `0432`/`0433` manufacturer << 16 | die id of each sensor (`54493220` = TI INA3221). `0434` configuration registers, sensor 0 << 16 | sensor 1. `0435` board power at the probe in mW. `0436` at teardown: good reads << 16 | failed reads.
- `4c470440`..`4c470448`: Tesla P100 (10de:15f8) memory-controller (FBPA) words after our own cold POST (module parameter `gp100_cold_fb`, default 7 = all three groups, 0 = off, only when `gp100_cold_post` POSTed the card in this load; `src/nvidia/kernel/gp100_devinit.rs`, codes in `src/nvidia/src/gpu/gp100_cold_fb.rs` `note`; report 36). `0440` result: the groups written (1 `0x9a0584 &= ~0x11000000` + `0x10ecc0 = ~0`, 2 `0x9a0450 &= ~6`, 4 the `0x9a0388`/`0x9a0474..0x9a048c` block), `0x80` read-only done, or `0x1000 | code` refused with nothing written (1 unknown bit, 2 not a P100, 3 a word holds a value NVIDIA's driver was never seen to read, 4 register access failed, 5 the 16 FBPA copies disagree); on a refusal `0441` is the register and `0442` the value read (errno for code 4). `0443` FBPA 0 `0x584` before (a card we cold-start reads `15004000`; after NVIDIA's driver `04004000`), `0444` `0x450 << 16 | 0x474` before (`08060000` cold, `08000003` after NVIDIA's driver), `0445` `0x388` before, `0448` `0x160` before, `0446`/`0447` the same words after the writes. No note at all with `gp100_cold_fb=0`.
- `4c470450`..`4c470457`: Tesla P100 board power through NVIDIA's PMU firmware (module parameter `gp100_pmgr`, `src/nvidia/kernel/gp100_pmgr.rs`, `src/nvidia/src/gpu/gp100_pmgr.rs`, report 37 and its addendum). `0450` once per request: stock index << 24 | status (#5..#9 the SETs, #137 PMGR_LOAD, #138/#167 THERM function 2 with `gp100_pmgr` bit 1, #153 the power status GET, #168 the unload; 0 answered, `0x1xxxx` the transport refused or failed, `0x20000` the transport stopped, `0x3xxxx` not built from the private image); the first status other than 0, or a PMU halt or guard trip once a request went out, stops PMGR for the module's life (`GP100 PMGR stopped`/`dropped` dmesg lines). `0451` the first board power reading in mW (channel 0 as read, before the 0..300 W window). `0452` seven values, reads only: moment (1 before the SETs, 2 before PMGR_LOAD, 3 at the first check after a halt or trip), then the power monitors' I2C port words CNTL 0xd040, override 0xd054, 0xd7a8, 0xd7d0, 0xd794, 0xd798. `0453` the same six words in the halt dump, read by the guard before its trip (after `03b6`). `0454` (`gp100_pmu_step` bit 9, 512: NVIDIA's PMU idle counter writes around the perfmon INIT #15, `gp100_replay::PMU_IDLE`) two values per moment: 1 right before #15 or 2 right after its answer, then how many of the 15 writes went through. `0450` status `0x40000`: a SET left out by `gp100_pmgr` bits 4, 8, 16 (nothing sent). Status GETs (#153) answered 0 are noted for the first three only; any other status always. `0455` (`gp100_pwr_cap`, `src/nvidia/src/gpu/gp100_power_cap.rs`, report 41) five values per power cap governor decision: kind (1 ceiling down one rung, 2 up one rung, 3 released, 4 over the cap at the floor rung, 5 no reading for 3 s), the 5 s mean (mW), the cap (mW, 0 cleared), the rung from, the rung to (`ffffffff`: released or none). `0456` (`gp100_util`, `src/nvidia/src/gpu/gp100_util.rs`, report 41 part C; only with the plan and without `gp100_pmu_step` bit 256) utilization from the PMU idle counters: once `fffffffe` then one value: how many of stock's 15 counter writes (`gp100_replay::PMU_IDLE`) went through (low byte), bit 8 when the reference control was written, and what it read before (bits 16..24); then for seconds 1..10 and every 60th, nine values: utilization.gpu in percent (100 x delta counter 3 / delta counter 2, `ffffffff` when counter 2 did not count), the one-second deltas of counters 2, 1, 3, 4, 5, 6, 7, and the second. Counter 2 is the reference (control "always"; stock leaves it unused, the host sets it only when it reads unused). `0457` (`gp100_pmgr`) the bring-up's early status GET, sent once when the plan starts to hold so that the first nvidia-smi has board power, was not answered 0: its status as in `0450`, or the error code (negative) when it failed; unlike the tick's GET this does not stop PMGR, and the tick reads as before (none when the transport stopped).
- `4c470458`..`4c47045d`: Tesla P100 clock plan moves and temperature (`src/nvidia/kernel/gp100_pmu.rs` `note`, report 54). `0458` a limit move up taken as arrived although its clock stayed just under the rung (`gp100_held_low`: same rails on both rungs, every request and sample answered 0, the full watch, steady samples between the origin's clock less 0.2 % and the target's less 0.2 %, both rails read back at their targets), 6 values: rung, origin GPC clock, rung GPC clock, lowest and highest sample (kHz), samples; `LIMIT_DONE` (`03d7`) then has outcome 5. `0459` a lowered ceiling or blocked rung expired after 600 s, 3 values: kind (1 ceiling, 2 blocked rung), rung, failed moves up in a row (kept). `045a` a move whose watch the node lock starved arrived by its samples on target, after `RUNG_ARRIVAL`, 3 values: ms from the first on-target sample of the last run to the arrival, gaps over 500 ms, longest gap (ms). `045b` a move whose clock did not arrive, after `RUNG_WATCH`, 3 values: rung, GPU temperature (C, sensor 0x20400; `ffffffff` none), 1 when `POINT_RAILS` follows. `045c` hold sampling at every change into (1) or out of (0) more than 0.2 % under the held clock, at most 64 per hold, 6 values: direction, ms into the hold, counter kHz, held kHz, temperature (C), change number. `045d` the host thermal ceiling (`gp100_thermal`, module parameter `gp100_thermal_c`), 5 values: kind (1 engaged after 3 readings at or above the threshold, 2 released after 30 s at 5 C or more under it, 3 no temperature reading), temperature (C), threshold (C), rung held, ceiling rung (`ffffffff`: none).
- `4c470470`..`4c47047e`: Tesla P100 (10de:15f8) clock-gating words NVIDIA's driver writes at every start (module parameter `gp100_gating`, default 0 = off; bits 1 memory side (FB, HSHUB, L2, crossbar), 2 FBPA broadcast `0x9a0000`/`0x9a0280` (write only), 4 host (bus, copy engines, FIFO, THERM, chiplet, PRI ring, perf), 8 graphics engine, `0x10` clear `0x200` bit 30 (display engine), `0x80` read-only; applied once per start after the GP100 graphics init, `src/nvidia/kernel/gp100_gate.rs`, table and codes in `src/nvidia/src/gpu/gp100_gating.rs`; report 40). `0470` result: groups written, refused groups `<< 8`, `0x80` read-only; or `0x8000_0000 | code << 16` with nothing read (1 unknown bit, 2 not a P100, 3 register access failed). `0471`/`0472` the first word that refused a group and the value read there. `0473`/`0474` `0x200` before and after. `0475`/`0476`/`0477` memory/host/graphics counts: words at NVIDIA's value before `<< 20` | after `<< 10` | words read. `0478`/`0479` FE `0x4041f0`, `047a`/`047b` FIFO `0x26ac`, `047c`/`047d` FB `0x100d10`, before and after. `047e` readable words that did not read back NVIDIA's value. No note at all with `gp100_gating=0`.
- `47520001`..`4752001a`: Volta GV100 GR/engine milestones (`4752001a 00000000` confirms clean teardown).
- `47530001`..`47530003`: GSP-RM boot milestones.
- `fb_size=0x...` in bring-up logs: **BAR1 aperture size, not total VRAM** (mapped from `gpu.bar1_size` in `rmapi_node.rs`); total VRAM is reported on the `FB length` line in the same `dmesg` output.
- `RM_CONTROL 0x2080xxxx status 0x56` (`NV_ERR_NOT_SUPPORTED`), `0x57` (`NV_ERR_OBJECT_NOT_FOUND`), or `0x1f` (`NV_ERR_INVALID_ARGUMENT`): Identifies the exact RM control command that `nvidia-smi` or `libcuda.so` expected for your architecture. `0x56` has two distinct causes: the command can be genuinely unimplemented for the addressed class on this chip generation, or the command can simply have been sent to an object whose class does not own it — see below before diagnosing an architecture gap.

To tell the two `0x56` cases apart, resolve who owns the command before blaming silicon. Dispatch looks up the command id against the addressed object's class and then its ancestor classes (the `resControlLookup` walk in `src/nvidia/src/rmapi/server.rs`; legacy v1 converter commands are synthesized separately) and returns `NOT_SUPPORTED` when neither owns it, before any handler executes — leaving the parameter buffer exactly as the caller passed it. Each exported method's owning class is the first field of its row in `src/nvidia/src/rmapi/control_table.rs`; the target object's client-facing class and the internal class those rows key on are both in `src/nvidia/src/resources.rs` (for example: client `0x0080` → internal `0xe0ac20` device, `0x2080` → `0x4b01b3` subdevice, `0x2081` → `0xb7a47c` binary API). Compare through the internal class — including ancestors — and a mismatch localizes the `0x56` to addressing, not to missing hardware support.

---

## 6. Step 4 — Filing a GPU Bring-Up Report

When opening a **GPU Bring-Up Report** issue on GitHub, please include:
1. **Hardware & environment:** `lspci -nnD | grep -i nvidia`, `uname -r`, distro, and installed NVIDIA userspace version (`modinfo -F version nvidia` or `nvidia-smi --version`).
2. **Exact commit & build command:** `git rev-parse --short HEAD` and whether you ran in VFIO or bare metal.
3. **`dmesg` excerpt:** `dmesg | grep -E 'nvidia_rs|NVRM|BUG|Oops|Call Trace'` covering load, workload, and unload.
4. **Userspace results:** Output of `nvidia-smi`, `cuInit`, and the first failing RM/UVM control hex code (if any).
5. **Stock baseline comparison (optional):** Output of the same command under stock `nvidia.ko` for side-by-side parity reference.

---

## 7. Step 5 — Exact-Logic REA Workflow (Fixing Divergences)

`nvdriver` follows a strict **REA-first** discipline — never guess register offsets, bitmasks, or RM status codes:

1. Locate the failing RM control code (e.g. `0x20802a0a`) in `src/nvidia/src/rmapi/control_table.rs` to find its `580.178.04` handler index (`_nv<N>rm`).
2. Disassemble / decompile `_nv<N>rm` and its HAL callees in NVIDIA `580.178.04`'s `nv-kernel.o_binary` (using Ghidra / `objdump -dr`) to recover exact struct layouts, field offsets, per-architecture HAL tables, and error ordering.
3. Implement the clean-room Rust algorithm in `#![no_std]`, add unit tests covering every architecture branch and error code, and verify `tools/validate_all.sh` + `make modules` before re-testing on hardware.

See [docs/PARITY_AND_UNLOCKS.md](PARITY_AND_UNLOCKS.md) and [docs/REPLAY_TESTING.md](REPLAY_TESTING.md) for current architecture parity status and offline replay testing details.
