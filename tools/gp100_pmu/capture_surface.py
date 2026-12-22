#!/usr/bin/env python3
# DRAFT (not run on server 123; scaffold only for the stage 17 window).
# Usage: root, python3 capture_surface.py --bdf 0000:02:00.0 --out DIR [--base 0x...]
#        python3 capture_surface.py --selftest      # offline, on a made-up surface in a file
#
# What it does (READ-ONLY):
#   1) opens /sys/bus/pci/devices/<BDF>/resource1 (BAR1 = VRAM aperture 16 GiB) O_RDONLY;
#   2) mmap PROT_READ;
#   3) searches VRAM for the PMU super-surface: at offset +0x10600 the surface stores its own
#      framebuffer address (see gp100_pmu_tables.rs:5-8, pmu_bar2.rs:644, SURFACE_ADDRESS_OFFSET);
#      checks the self-reference (u64 at ptr+0x10600 == ptr) and BOARDOBJGRP group signatures
#      (surface[offset+2] == class for 9 PERF/PMGR groups and 13 other member regions);
#   4) dumps the whole surface (0x207A00 bytes) to surface-<bus>.bin + meta-<bus>.json;
#   5) parses the HPQ/LPQ/MSGQ queues inside the surface (0x200/0x8200/0x10200) and writes
#      queue-elements-<bus>.bin (region 0x200..0x10600) + queues-<bus>.json.
#
# No writes to BAR1/sysfs/registers: only O_RDONLY/PROT_READ.
# If the card is still bound to stock and reading resource1 fails (or the surface is not found),
# the script returns a non-zero code; the calling bash script tries to unbind the card and retries.

import argparse
import contextlib
import hashlib
import io
import json
import mmap
import os
import struct
import sys
import tempfile
import time
from pathlib import Path

SURFACE_BYTES = 0x207A00          # gp107_pmu_init::SURFACE_BYTES == gp100 SURFACE_BYTES
SELF_PTR_OFFSET = 0x10600         # pmu_bar2::SURFACE_ADDRESS_OFFSET
PAGE = 0x1000
HPQ_OFFSET, LPQ_OFFSET, MSGQ_OFFSET = 0x200, 0x8200, 0x10200
COMMAND_ELEMENT, MESSAGE_ELEMENT, ELEMENTS = 0x800, 0x40, 16
REQUEST_OFFSET = 0x14             # pmu_fbq::REQUEST_OFFSET
QUEUE_DUMP_OFFSET = HPQ_OFFSET
QUEUE_DUMP_BYTES = MSGQ_OFFSET + ELEMENTS * MESSAGE_ELEMENT - HPQ_OFFSET  # 0x10400: HPQ + LPQ + MSGQ

# IMAGE_ENTRIES member records (gp100_replay.rs:110-135): (stock, unit, class, offset, size)
MEMBER_ENTRIES = [
    (1, 0x13, 0x1C, 0x1D1130, 0x8410),
    (2, 0x13, 0x1B, 0x1C0200, 0x10F30),
    (3, 0x13, 0x19, 0x1A23B0, 0x1DE50),
    (4, 0x13, 0x1A, 0x15A2A0, 0x48110),
    (5, 0x18, 0x2A, 0x1B6E0, 0x210),
    (6, 0x18, 0x26, 0x1B0D0, 0x610),
    (7, 0x18, 0x27, 0x132B0, 0x7E20),
    (8, 0x18, 0x28, 0x203B0, 0x3240),
    (9, 0x18, 0x29, 0x1BCF0, 0x46C0),
    (17, 0x0E, 0x13, 0x1E4B50, 0x810),
    (18, 0x0E, 0x12, 0x1E5770, 0xA20),
    (19, 0x0E, 0x14, 0x1E5360, 0x410),
    (25, 0x14, 0x22, 0x3C4B0, 0x410),
    (26, 0x14, 0x23, 0x394B0, 0x3000),
    (27, 0x14, 0x24, 0x3CAE0, 0x1250),
    (30, 0x0D, 0x01, 0x79D30, 0x3270),
    (31, 0x0D, 0x02, 0x7F3F0, 0xAF80),
    (32, 0x0D, 0x03, 0x79500, 0x830),
    (33, 0x0D, 0x04, 0x7EBC0, 0x830),
    (34, 0x0D, 0x05, 0x8A370, 0x10110),
    (37, 0x0D, 0x06, 0x7CFA0, 0x1C20),
    (10, 0x0C, 0x00, 0x43A60, 0x410),
]
# body records (not stored in the surface; RPC bodies are captured separately): (stock, unit, function, size)
BODY_ENTRIES = [
    (24, 0x14, 0x03, 4),
    (40, 0x13, 0x0D, 0x204),
    (11, 0x0C, 0x01, 12),
]
# 9 PERF/PMGR groups (#1..9): expected class in byte +2 of the group header
PERF_PMGR_CLASS = {0x1D1130: 0x1C, 0x1C0200: 0x1B, 0x1A23B0: 0x19, 0x15A2A0: 0x1A,
                   0x1B6E0: 0x2A, 0x1B0D0: 0x26, 0x132B0: 0x27, 0x203B0: 0x28, 0x1BCF0: 0x29}


def die(msg, code=1):
    print(f"ERROR: {msg}", file=sys.stderr)
    sys.exit(code)


def bdf_bus(bdf):
    """0000:02:00.0 -> '02'."""
    return bdf.split(":")[1]


def read_u64(mm, off):
    return struct.unpack_from("<Q", mm, off)[0]


def read_u32(mm, off):
    return struct.unpack_from("<I", mm, off)[0]


def open_bar1(bdf):
    path = f"/sys/bus/pci/devices/{bdf}/resource1"
    if not os.path.exists(path):
        die(f"{path} not found", 2)
    try:
        fd = os.open(path, os.O_RDONLY)
    except OSError as exc:
        die(f"open {path}: {exc} (root required; resource1 is root-only whether the driver is bound or unbound)", 2)
    try:
        size = os.fstat(fd).st_size
        if size < SURFACE_BYTES:
            die(f"{path}: size {size} is smaller than surface {SURFACE_BYTES}", 2)
        mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ)
    except OSError as exc:
        os.close(fd)
        die(f"mmap {path}: {exc}", 2)
    return fd, mm, size


def surface_signature(mm, base):
    """Check the self-pointer and group signatures. Returns (ok_self, perf_ok, member_ok, details)."""
    details = {}
    ok_self = False
    if base < 0 or base + SURFACE_BYTES > len(mm):
        return False, 0, 0, details
    ptr = struct.unpack_from("<Q", mm, base + SELF_PTR_OFFSET)[0]
    ok_self = (ptr == base)
    details["self_ptr"] = f"0x{ptr:x}"
    details["self_ptr_offset"] = f"0x{base + SELF_PTR_OFFSET:x}"
    perf_ok = 0
    for off, cls in PERF_PMGR_CLASS.items():
        b = bytes(mm[base + off: base + off + 4])
        good = (len(b) == 4 and b[2] == cls and b[0] in (1, 2, 5))
        details[f"group_{off:06x}"] = {"bytes": b.hex(), "class": f"0x{cls:02x}", "ok": good}
        perf_ok += 1 if good else 0
    member_ok = 0
    for stock, _unit, cls, off, _size in MEMBER_ENTRIES:
        b = bytes(mm[base + off: base + off + 4])
        good = (len(b) == 4 and b[2] == cls)
        if good:
            member_ok += 1
    details["perf_ok"] = perf_ok
    details["member_ok"] = member_ok
    return ok_self, perf_ok, member_ok, details


def find_surface(mm, vram, scan_timeout, progress=True):
    """Scan VRAM in 4 KiB steps: look for a page whose +0x10600 holds its own address."""
    t0 = time.monotonic()
    candidates = []
    scanned = 0
    next_report = 0
    unpack = struct.Struct("<Q").unpack_from
    for base in range(0, vram - SURFACE_BYTES + 1, PAGE):
        ptr = unpack(mm, base + SELF_PTR_OFFSET)[0]
        if ptr == base:
            candidates.append(base)
            if progress:
                print(f"  candidate base=0x{base:x} (self-pointer matched)", file=sys.stderr)
            continue
        # Fallback: self-pointer points to another page (unlikely).
        if ptr and ptr % PAGE == 0 and ptr + SURFACE_BYTES <= vram and ptr != base:
            try:
                if unpack(mm, ptr + SELF_PTR_OFFSET)[0] == ptr:
                    candidates.append(ptr)
                    if progress:
                        print(f"  candidate ptr=0x{ptr:x} (found via self-pointer from 0x{base:x})", file=sys.stderr)
            except Exception:
                pass
        scanned += PAGE
        if progress and base >= next_report:
            dt = time.monotonic() - t0
            print(f"  scan: 0x{base:x} / 0x{vram:x} ({scanned/1048576:.0f} MiB, {dt:.1f} s)",
                  file=sys.stderr)
            next_report = base + 0x40000000
        if scan_timeout and (time.monotonic() - t0) > scan_timeout:
            print(f"  scan stopped on timeout {scan_timeout} s at 0x{base:x}", file=sys.stderr)
            break
    # Deduplicate while preserving order
    seen = set()
    uniq = []
    for c in candidates:
        if c not in seen:
            seen.add(c)
            uniq.append(c)
    return uniq, scanned


def describe_queues(mm, base):
    """Parse HPQ/LPQ/MSGQ elements in the surface (to find the latest requests and #11/#24/#40 bodies)."""
    out = {"hpq": [], "lpq": [], "msgq": []}
    for qname, qoff, count, esize in (("hpq", HPQ_OFFSET, ELEMENTS, COMMAND_ELEMENT),
                                      ("lpq", LPQ_OFFSET, ELEMENTS, COMMAND_ELEMENT),
                                      ("msgq", MSGQ_OFFSET, ELEMENTS, MESSAGE_ELEMENT)):
        for i in range(count):
            off = base + qoff + i * esize
            el = bytes(mm[off: off + esize])
            if not any(el):
                continue
            rec = {"index": i, "offset": qoff + i * esize, "nonzero": sum(1 for x in el if x)}
            if qname in ("hpq", "lpq") and esize == COMMAND_ELEMENT:
                rec["index_word"] = struct.unpack_from("<I", el, 0)[0]
                rec["heap_bytes"] = struct.unpack_from("<H", el, 4)[0]
                rec["heap_offset"] = struct.unpack_from("<H", el, 6)[0]
                rec["cmd_byte8"] = el[8]
                rec["cmd_byte9"] = el[9]
                rec["cmd_byte10"] = el[10]
                rec["sequence"] = el[11]
                rec["flags"] = el[13]
                rec["request_addr"] = struct.unpack_from("<I", el, 0x10)[0]
                req = el[REQUEST_OFFSET: REQUEST_OFFSET + 64]
                rec["request_head_hex"] = req.hex()
                if len(req) >= 3:
                    rec["request_flags"] = req[0]
                    rec["request_unit"] = req[1]
                    rec["request_function"] = req[2]
            else:
                rec["head_hex"] = el[:0x20].hex()
            out[qname].append(rec)
    return out


def selftest():
    """Offline: a made-up surface in a file instead of BAR1; no device is opened."""
    base, size = 0x3000, 0x3000 + SURFACE_BYTES
    fake = bytearray(size)
    struct.pack_into("<Q", fake, base + SELF_PTR_OFFSET, base)
    unsigned = bytes(fake)                       # the self-pointer alone
    for off, cls in PERF_PMGR_CLASS.items():
        fake[base + off: base + off + 4] = bytes([1, 0xFF, cls, 0])
    last = MSGQ_OFFSET + (ELEMENTS - 1) * MESSAGE_ELEMENT
    fake[base + last: base + last + 4] = b"\x11\x22\x33\x44"
    request = LPQ_OFFSET + 3 * COMMAND_ELEMENT + REQUEST_OFFSET
    fake[base + request: base + request + 3] = bytes([0, 0x0D, 0x0B])

    def run(content, out, *more):
        path = Path(td) / "bar1.bin"
        path.write_bytes(content)

        def from_file(_bdf):
            fd = os.open(path, os.O_RDONLY)
            return fd, mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ), size
        globals()["open_bar1"] = from_file
        try:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                return main(["--bdf", "0000:02:00.0", "--out", str(Path(td) / out), "--quiet", *more])
        except SystemExit as exc:
            return exc.code

    real = open_bar1
    try:
        with tempfile.TemporaryDirectory() as td:
            for out, more in (("scan", ()), ("base", ("--base", hex(base)))):
                assert run(bytes(fake), out, *more) == 0
                folder = Path(td) / out
                surface = (folder / "surface-02.bin").read_bytes()
                assert surface == bytes(fake[base:])
                # the dump and the description hold all three queues, to the last message
                queues = (folder / "queue-elements-02.bin").read_bytes()
                assert queues == surface[0x200:0x10600]
                found = json.loads((folder / "queues-02.json").read_text())
                assert [r["index"] for r in found["msgq"]] == [ELEMENTS - 1]
                assert [(r["index"], r["request_unit"]) for r in found["lpq"]] == [(3, 0x0D)]
            # a page that only holds its own address is no surface, found or given
            for out, more in (("scan-no", ()), ("base-no", ("--base", hex(base)))):
                assert run(unsigned, out, *more) == 3
                assert not list((Path(td) / out).iterdir())
            assert describe_queues(surface, 0)["msgq"][0]["head_hex"].startswith("11223344")
    finally:
        globals()["open_bar1"] = real
    print("SELFTEST OK")
    return 0


def main(argv=None):
    if (sys.argv[1:] if argv is None else argv) == ["--selftest"]:
        return selftest()
    ap = argparse.ArgumentParser(description="Dump the P100 PMU super-surface from BAR1 (read-only)")
    ap.add_argument("--bdf", required=True, help="PCI BDF, e.g. 0000:02:00.0")
    ap.add_argument("--out", required=True, help="output directory for dumps")
    ap.add_argument("--base", default=None, help="known FB address of the surface (hex), skip the scan")
    ap.add_argument("--scan-timeout", type=int, default=240, help="VRAM scan timeout, s (0 = none)")
    ap.add_argument("--label", default="", help="label in meta (e.g. bound/unbound)")
    ap.add_argument("--no-queue-dump", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    outdir = Path(args.out)
    outdir.mkdir(parents=True, exist_ok=True)
    bus = bdf_bus(args.bdf)
    fd, mm, vram = open_bar1(args.bdf)
    t0 = time.monotonic()
    try:
        candidates = []
        scanned = 0
        if args.base is not None:
            base = int(args.base, 0)
            if base + SURFACE_BYTES > vram:
                die(f"--base 0x{base:x} outside VRAM 0x{vram:x}", 3)
            ok_self, perf_ok, member_ok, details = surface_signature(mm, base)
            if not args.quiet:
                print(f"{args.bdf}: base=0x{base:x} self={ok_self} perf={perf_ok}/9 member={member_ok}/{len(MEMBER_ENTRIES)}")
                print(json.dumps(details, indent=2, ensure_ascii=False))
            if not (ok_self and perf_ok >= 1):
                die(f"--base 0x{base:x}: signatures do not confirm the surface (self={ok_self}, perf={perf_ok}/9)", 3)
            candidates = [base]
        else:
            if not args.quiet:
                print(f"{args.bdf}: BAR1 {vram} bytes, searching for surface (self-pointer @ +0x{0x10600:x})...", file=sys.stderr)
            candidates, scanned = find_surface(mm, vram, args.scan_timeout, progress=not args.quiet)
            if not candidates:
                die(f"{args.bdf}: surface not found (scanned 0x{scanned:x} of 0x{vram:x})", 3)

        # Score all candidates, pick the best one
        scored = []
        for base in candidates:
            ok_self, perf_ok, member_ok, details = surface_signature(mm, base)
            scored.append((perf_ok, member_ok, ok_self, base, details))
        scored.sort(key=lambda t: (t[0] + t[1], t[2]), reverse=True)
        perf_ok, member_ok, ok_self, base, details = scored[0]
        if not args.quiet:
            print(f"{args.bdf}: selected surface base=0x{base:x}: self={ok_self} perf={perf_ok}/9 "
                  f"member={member_ok}/{len(MEMBER_ENTRIES)}; candidates total {len(candidates)}")
        if not (ok_self and perf_ok >= 1):
            die(f"{args.bdf}: best candidate 0x{base:x} has no surface signature (self={ok_self}, "
                f"perf={perf_ok}/9, {len(candidates)} candidates); nothing written", 3)
        if perf_ok < 5:
            print(f"WARNING: {args.bdf}: only {perf_ok}/9 PERF/PMGR signatures — "
                  f"stock may not have finished init or the layout differs", file=sys.stderr)

        data = bytes(mm[base: base + SURFACE_BYTES])
        sha = hashlib.sha256(data).hexdigest()
        surf_path = outdir / f"surface-{bus}.bin"
        surf_path.write_bytes(data)

        regions = []
        for stock, unit, cls, off, size in MEMBER_ENTRIES:
            reg = data[off: off + size]
            nz = sum(1 for x in reg if x)
            sig = reg[0:4].hex()
            regions.append({"stock": stock, "unit": unit, "class": cls, "offset": off, "size": size,
                            "nonzero": nz, "head_hex": sig, "signature_ok": len(reg) == size and reg[2] == cls,
                            "all_zero": nz == 0})
        bodies = [{"stock": s, "unit": u, "function": f, "size": n,
                   "note": "RPC body is not stored in the surface (captured separately)"}
                  for s, u, f, n in BODY_ENTRIES]

        queue_info = None
        if not args.no_queue_dump:
            qbin_path = outdir / f"queue-elements-{bus}.bin"
            qbin_path.write_bytes(data[QUEUE_DUMP_OFFSET: QUEUE_DUMP_OFFSET + QUEUE_DUMP_BYTES])
            # from the saved copy: the card goes on writing the queues in `mm`
            queue_info = describe_queues(data, 0)
            (outdir / f"queues-{bus}.json").write_text(
                json.dumps(queue_info, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
            if not args.quiet:
                for qn in ("hpq", "lpq"):
                    for rec in queue_info[qn]:
                        if "request_unit" in rec:
                            print(f"  {qn.upper()}[{rec['index']}] seq={rec['sequence']} "
                                  f"heap_bytes=0x{rec['heap_bytes']:x} req unit=0x{rec['request_unit']:02x} "
                                  f"fn=0x{rec['request_function']:02x} flags=0x{rec['request_flags']:02x} "
                                  f"head={rec['request_head_hex'][:32]}")

        meta = {
            "tool": "capture_surface.py (draft stock-trace-20261220)",
            "bdf": args.bdf,
            "bus": bus,
            "label": args.label,
            "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "bar1_bytes": vram,
            "base": base,
            "base_hex": f"0x{base:x}",
            "surface_bytes": SURFACE_BYTES,
            "surface_sha256": sha,
            "scan_seconds": round(time.monotonic() - t0, 2),
            "scanned_bytes": scanned,
            "candidates": [f"0x{c:x}" for c in candidates],
            "signature": details,
            "perf_ok": perf_ok,
            "member_ok": member_ok,
            "regions": regions,
            "bodies_expected": bodies,
            "queues": queue_info,
        }
        meta_path = outdir / f"meta-{bus}.json"
        meta_path.write_text(json.dumps(meta, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"{args.bdf}: OK surface-{bus}.bin ({len(data)} B) sha256={sha} base=0x{base:x} -> {surf_path}")
        print(f"{args.bdf}: meta -> {meta_path}; regions: {sum(1 for r in regions if not r['all_zero'])}/{len(regions)} non-empty, "
              f"signature_ok {sum(1 for r in regions if r['signature_ok'])}/{len(regions)}")
        return 0
    finally:
        try:
            mm.close()
        except Exception:
            pass
        os.close(fd)


if __name__ == "__main__":
    sys.exit(main())
