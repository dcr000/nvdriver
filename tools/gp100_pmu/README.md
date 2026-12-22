# gp100_pmu tools

Standalone helpers for capturing GP100 P100 per-card PMU data and building the
`gp100-replay-<bus>.bin` (GP1RPLY2) and ladder tables used with
`gp100_pmu_step=15` (`gp100_pmu_rtos=4 gp100_pmu_perf=1 gp100_pmu_hub=1
gp100_pmu_plan_top=0 gp100_pmu_ladder=0`; see the `gp100_pmu_ladder` change).

These scripts do not contain NVIDIA code, firmware, or stock-driver bytes. They
read data from the card and driver distribution on the machine where they run.
The firmware image `gp100.fw` (580.178.04) is extracted from your own
distribution: `tools/extract_gv100_firmware.py`.

| Script | Purpose |
|---|---|
| `capture_surface.py` | Capture the P100 PMU super-surface (22 member records) from your card. |
| `build_replay.py` | Build `gp100-replay-<bus>.bin` (GP1RPLY2: 16-byte header, 25 entries with per-entry CRC32 and data) from captured records; the report goes to `<out>-report` (or `--report-dir`), so `--out` holds images only; `--check` validates an image. |
| `build_ladder_data.py` | Build `ladder_data.json` (ladder rungs, evaluated ranges, first point, duty cap, guard, outer limit) from measured points. |
| `capture_ladder_stock.py` | Read-only capture on a card that runs the stock 580 driver: `surface` (find and dump the super-surface), `sniff` (record the PMU queue elements as they change: the measured points), `sample` (registers and `nvidia-smi`, a few times a second). |
| `stock_load.py` | A load for the measurements: a CUDA kernel of dependent FMAs on the given devices for `--seconds` (through `libcuda.so.1`; no toolkit needed). |

None of these scripts stops a service, loads or unloads a driver, or sets a
clock. A measurement window is: load the stock driver yourself, start `sniff`
and `sample`, run the load (`stock_load.py` or your own) at the application
clocks to be measured, then bring back the driver you use.

Recorded per-card tables are device-specific: a PCI address is not a card
identity, so the driver withholds them by default (`gp100_pmu_ladder=1`) and
only uses them with an explicit `=0` on the card they were captured from.

The research queue sniffer used during development (`sniff_lpq.py`) is not
included.
