#!/usr/bin/env python3
# DRAFT (stage 17; not run on server 123, only py_compile and --selftest checked).
#
# Build a per-card GP1RPLY2 replay image for nvidia_rs (gp100_replay::Image) from:
#   - a dump of the super-surface after stock init (surface-<bus>.bin, capture_surface.py);
#   - emitted files from gp100_pmu_tables::emit for the VBIOS (for #1..9 — cross-check/fallback);
#   - RPC bodies (#11, #24, #40) from bodies/<stock>.bin (captured separately or parsed by hand)
#     or zero stubs with --allow-stubs (explicitly marked in the report; an image
#     with stubs must NOT go on hardware without understanding the consequences).
#
# Format (gp100_replay.rs):
#   header 16 B: magic "GP1RPLY2" (8), count u32 LE (=25), total_len u32 LE;
#   25 records in IMAGE_ENTRIES order (gp100_replay.rs:110-135):
#     record header 20 B: stock u8, kind u8, unit u8, id u8,
#                         offset u32, size u32, crc32 u32, used u32 (all LE);
#     data: used bytes (used <= size, used % 4 == 0); tail up to size is zero padding;
#     crc32 = zlib.crc32(data[:used] + zeros up to size) = zlib.crc32(region_size).
#   member (kind=1): offset/size — region in the super-surface, data = surface[offset:offset+size];
#   body   (kind=2): offset=0x10, size — length of the RPC body, data = body.
#
# Usage:
#   build_replay.py --bus 02 --surface DIR/surface-02.bin --emitted DIR/emitted/card1 \
#       --bodies DIR/bodies --out DIR/ready [--allow-stubs] [--rom FILE] [--report-dir DIR]
#   (the image goes to DIR/ready, its report to DIR/ready-report unless --report-dir says else)
#   build_replay.py --check DIR/ready/gp100-replay-02.bin
#   build_replay.py --selftest            # offline format check on synthetic data
#
# Check with the Rust parser (after building, in worktree ~/worktree-p100-master-20261220):
#   NV_RS_P100_IMAGES=<DIR>/ready cargo test -p nv-rs-core p100_vbios_images_parse_and_build -- --nocapture

import argparse
import contextlib
import hashlib
import io
import json
import struct
import sys
import tempfile
import zlib
from pathlib import Path

MAGIC_V1 = b"GP1RPLY1"
MAGIC_V2 = b"GP1RPLY2"
HEADER_BYTES = 16
RECORD_HEADER_BYTES = 20
KIND_MEMBER = 1
KIND_BODY = 2

# Exact copy of IMAGE_ENTRIES from src/nvidia/src/gpu/gp100_replay.rs:110-135 (worktree be40228a).
# (stock, kind, unit, id, offset, size)
IMAGE_ENTRIES = [
    (1, KIND_MEMBER, 0x13, 0x1C, 0x1D1130, 0x8410),
    (2, KIND_MEMBER, 0x13, 0x1B, 0x1C0200, 0x10F30),
    (3, KIND_MEMBER, 0x13, 0x19, 0x1A23B0, 0x1DE50),
    (4, KIND_MEMBER, 0x13, 0x1A, 0x15A2A0, 0x48110),
    (5, KIND_MEMBER, 0x18, 0x2A, 0x1B6E0, 0x210),
    (6, KIND_MEMBER, 0x18, 0x26, 0x1B0D0, 0x610),
    (7, KIND_MEMBER, 0x18, 0x27, 0x132B0, 0x7E20),
    (8, KIND_MEMBER, 0x18, 0x28, 0x203B0, 0x3240),
    (9, KIND_MEMBER, 0x18, 0x29, 0x1BCF0, 0x46C0),
    (17, KIND_MEMBER, 0x0E, 0x13, 0x1E4B50, 0x810),
    (18, KIND_MEMBER, 0x0E, 0x12, 0x1E5770, 0xA20),
    (19, KIND_MEMBER, 0x0E, 0x14, 0x1E5360, 0x410),
    (24, KIND_BODY, 0x14, 0x03, 0x10, 4),
    (25, KIND_MEMBER, 0x14, 0x22, 0x3C4B0, 0x410),
    (26, KIND_MEMBER, 0x14, 0x23, 0x394B0, 0x3000),
    (27, KIND_MEMBER, 0x14, 0x24, 0x3CAE0, 0x1250),
    (30, KIND_MEMBER, 0x0D, 0x01, 0x79D30, 0x3270),
    (31, KIND_MEMBER, 0x0D, 0x02, 0x7F3F0, 0xAF80),
    (32, KIND_MEMBER, 0x0D, 0x03, 0x79500, 0x830),
    (33, KIND_MEMBER, 0x0D, 0x04, 0x7EBC0, 0x830),
    (34, KIND_MEMBER, 0x0D, 0x05, 0x8A370, 0x10110),
    (37, KIND_MEMBER, 0x0D, 0x06, 0x7CFA0, 0x1C20),
    (40, KIND_BODY, 0x13, 0x0D, 0x10, 0x204),
    (10, KIND_MEMBER, 0x0C, 0x00, 0x43A60, 0x410),
    (11, KIND_BODY, 0x0C, 0x01, 0x10, 12),
]
V1_RECORDS = 23
MEMBER_STOCKS_EMITTED = {1, 2, 3, 4, 5, 6, 7, 8, 9}
BODY_STOCKS = {11, 24, 40}


def crc32_region(data, size):
    """CRC32 of a region: data (<=size) + zero padding up to size (as Crc32::update + zeros in gp100_replay)."""
    assert len(data) <= size
    return zlib.crc32(data + b"\0" * (size - len(data))) & 0xFFFFFFFF


def trim_used(data):
    """Length of the meaningful part (trailing zeros stripped, rounded up to 4)."""
    end = len(data)
    while end > 0 and data[end - 1] == 0:
        end -= 1
    used = (end + 3) & ~3
    return min(used, len(data))


def build_image(surface, emitted_dir, bodies_dir, allow_stubs):
    """Return (image_bytes, report). Raises RuntimeError when bodies are missing without stubs."""
    report = {"entries": [], "warnings": [], "missing_bodies": [], "stubs": [],
              "all_zero_members": [], "emitted_mismatches": [], "all_zero_emitted_fallback": []}
    missing = []
    records = []
    for (stock, kind, unit, entry_id, offset, size) in IMAGE_ENTRIES:
        source = None
        warnings = []
        if kind == KIND_MEMBER:
            if offset + size > len(surface):
                raise RuntimeError(f"#{stock}: region 0x{offset:x}+0x{size:x} outside surface ({len(surface)} B)")
            region = surface[offset: offset + size]
            source = "surface"
            if not any(region):
                report["all_zero_members"].append(stock)
                warnings.append("region is empty (stock probably did not reach this entry?)")
            if stock in MEMBER_STOCKS_EMITTED and emitted_dir is not None:
                ep = Path(emitted_dir) / f"{offset:06x}.bin"
                if ep.exists():
                    em = ep.read_bytes()
                    if len(em) != size:
                        warnings.append(f"emitted {ep.name}: size {len(em)} != {size}")
                    elif em != region:
                        report["emitted_mismatches"].append(stock)
                        diffs = sum(1 for a, b in zip(em, region) if a != b)
                        warnings.append(f"surface != VBIOS-emit ({diffs} bytes differ)")
                        if not any(region):
                            region = em
                            source = "emitted-fallback"
                            report["all_zero_emitted_fallback"].append(stock)
                    else:
                        source = "surface==emitted"
                else:
                    warnings.append(f"emitted {ep.name} missing")
            data = region
        else:
            body_path = None
            if bodies_dir is not None:
                p = Path(bodies_dir) / f"{stock}.bin"
                if p.exists():
                    body_path = p
            if body_path is not None:
                data = body_path.read_bytes()
                if len(data) != size:
                    raise RuntimeError(f"#{stock}: body {body_path} has size {len(data)}, expected {size}")
                source = "body-file"
            elif allow_stubs:
                data = b"\0" * size
                source = "stub-zeros"
                report["stubs"].append(stock)
                report["missing_bodies"].append(stock)
                warnings.append("STUB (zeros): real RPC body not found; image is NOT for hardware")
            else:
                missing.append(stock)
                continue
        used = trim_used(data)
        crc = crc32_region(data, size)
        head = struct.pack("<BBBBIIII", stock, kind, unit, entry_id, offset, size, crc, used)
        records.append((head, data[:used]))
        report["entries"].append({
            "stock": stock, "kind": "member" if kind == KIND_MEMBER else "body",
            "unit": unit, "id_or_function": entry_id, "offset": offset, "size": size,
            "used": used, "crc32": f"0x{crc:08x}", "source": source,
            "data_sha256": hashlib.sha256(data).hexdigest(), "warnings": warnings,
        })
    if missing:
        raise LookupError(f"no bodies for records {missing}; provide bodies/<stock>.bin or pass --allow-stubs")
    body = b"".join(head + data for head, data in records)
    total = HEADER_BYTES + len(body)
    image = MAGIC_V2 + struct.pack("<II", len(IMAGE_ENTRIES), total) + body
    ok, errors, _summary = verify_image(image)
    if not ok:
        raise RuntimeError("image self-check failed: " + "; ".join(errors))
    report["total_bytes"] = total
    report["sha256"] = hashlib.sha256(image).hexdigest()
    return image, report


def verify_image(blob):
    """Independent GP1RPLY2 parser (like Image::parse). Returns (ok, errors, summary)."""
    errors = []
    if len(blob) < HEADER_BYTES:
        return False, ["file shorter than header"], {}
    magic = bytes(blob[:8])
    if magic == MAGIC_V2:
        entries = IMAGE_ENTRIES
    elif magic == MAGIC_V1:
        entries = IMAGE_ENTRIES[:V1_RECORDS]
    else:
        return False, [f"unknown magic {magic!r}"], {}
    count, total = struct.unpack_from("<II", blob, 8)
    if total != len(blob):
        errors.append(f"total_len {total} != file size {len(blob)}")
    if count != len(entries):
        errors.append(f"count {count} != {len(entries)}")
    at = HEADER_BYTES
    out = []
    for (stock, kind, unit, entry_id, offset, size) in entries:
        if at + RECORD_HEADER_BYTES > len(blob):
            errors.append(f"#{stock}: truncated record header")
            break
        h = blob[at: at + RECORD_HEADER_BYTES]
        s, k, u, ident, off, sz, crc, used = struct.unpack("<BBBBIIII", h)
        if (s, k, u, ident, off, sz) != (stock, kind, unit, entry_id, offset, size):
            errors.append(f"#{stock}: record header does not match IMAGE_ENTRIES: "
                          f"{(s, k, u, ident, off, sz)} != {(stock, kind, unit, entry_id, offset, size)}")
            break
        at += RECORD_HEADER_BYTES
        if used > sz or used % 4 != 0:
            errors.append(f"#{stock}: used={used} (size={sz}) is invalid")
            break
        if at + used > len(blob):
            errors.append(f"#{stock}: missing {used} B of data")
            break
        stored = blob[at: at + used]
        calc = crc32_region(stored, sz)
        if calc != crc:
            errors.append(f"#{stock}: CRC 0x{calc:08x} != 0x{crc:08x}")
        at += used
        out.append({"stock": stock, "used": used, "size": sz, "crc32": f"0x{crc:08x}"})
    if at != len(blob) and not errors:
        errors.append(f"trailing bytes at end: {len(blob) - at}")
    summary = {"magic": magic.decode("latin1"), "count": count, "total": total,
               "records": out, "sha256": hashlib.sha256(blob).hexdigest()}
    return not errors, errors, summary


def default_report_dir(outdir):
    """<out>-report next to --out, which holds images only (the test above parses it)."""
    outdir = Path(outdir).resolve()
    return outdir.parent / (outdir.name + "-report")


def selftest():
    """Offline format self-test: synthetic surface + stubs, checks verify_image."""
    size_surface = 0x207A00
    surf = bytearray(size_surface)
    # #1..9 — non-empty signatures (need not match VBIOS-emit)
    for (stock, kind, unit, entry_id, offset, size) in IMAGE_ENTRIES:
        if kind == KIND_MEMBER and offset + 4 <= size_surface:
            surf[offset: offset + 4] = bytes([1, 0xFF, entry_id, 0])
    image, report = build_image(bytes(surf), None, None, allow_stubs=True)
    ok, errors, summary = verify_image(image)
    if not ok:
        print("SELFTEST FAIL:", errors)
        return 1
    # Corrupting one byte must break the CRC
    bad = bytearray(image)
    bad[HEADER_BYTES + RECORD_HEADER_BYTES] ^= 1
    ok2, errors2, _ = verify_image(bytes(bad))
    if ok2:
        print("SELFTEST FAIL: corrupted image passed verification")
        return 1
    # Check: without --allow-stubs bodies are mandatory
    try:
        build_image(bytes(surf), None, None, allow_stubs=False)
        print("SELFTEST FAIL: missing bodies did not raise an error")
        return 1
    except LookupError:
        pass
    # A whole run: only the image in --out, the report next to it (or in --report-dir)
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        top = Path(td).resolve()
        (top / "surface.bin").write_bytes(bytes(surf))
        run = ["--bus", "02", "--surface", str(top / "surface.bin"), "--allow-stubs"]
        codes = [main(run + ["--out", f"{top / 'ready'}/"]),
                 main(run + ["--out", str(top / "two"), "--report-dir", str(top / "else")])]
        found = sorted(str(p.relative_to(top)) for p in top.rglob("gp100-*"))
    if codes != [0, 0] or found != [
            "else/gp100-replay-02.report.json", "ready-report/gp100-replay-02.report.json",
            "ready/gp100-replay-02.bin", "two/gp100-replay-02.bin"]:
        print("SELFTEST FAIL: files of a run:", codes, found)
        return 1
    print(f"SELFTEST OK: {summary['count']} records, {summary['total']} B, sha256={summary['sha256'][:16]}…, "
          f"stubs={report['stubs']}, record-0 used={summary['records'][0]['used']}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="Build/verify gp100-replay-<bus>.bin (GP1RPLY2)")
    ap.add_argument("--bus", choices=["02", "03"], help="card bus number (02 or 03)")
    ap.add_argument("--surface", help="surface-<bus>.bin (super-surface dump)")
    ap.add_argument("--emitted", help="emitted/cardN directory (<offset:06x>.bin files for #1..9)")
    ap.add_argument("--bodies", help="directory with <stock>.bin bodies (#11/#24/#40)")
    ap.add_argument("--rom", help="VBIOS ROM of this card (for the report/sha256 only)")
    ap.add_argument("--out", help="output directory for gp100-replay-<bus>.bin")
    ap.add_argument("--report-dir", help="directory for gp100-replay-<bus>.report.json (default: <out>-report; "
                                         "not --out, which the NV_RS_P100_IMAGES test reads)")
    ap.add_argument("--allow-stubs", action="store_true", help="allow zero stubs for bodies (marked in the report)")
    ap.add_argument("--check", metavar="FILE", help="verify an existing GP1RPLY2 image")
    ap.add_argument("--selftest", action="store_true", help="offline self-test on synthetic data")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()
    if args.check:
        blob = Path(args.check).read_bytes()
        ok, errors, summary = verify_image(blob)
        print(json.dumps({"file": args.check, "ok": ok, "errors": errors, "summary": summary},
                         indent=1, ensure_ascii=False))
        return 0 if ok else 4
    if not (args.bus and args.surface and args.out):
        ap.error("--bus, --surface and --out are required (or --check/--selftest)")
    surface = Path(args.surface).read_bytes()
    if len(surface) != 0x207A00:
        print(f"WARNING: surface size {len(surface)} != 0x207A00", file=sys.stderr)
    try:
        image, report = build_image(surface, args.emitted, args.bodies, args.allow_stubs)
    except LookupError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 3
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    outdir = Path(args.out)
    outdir.mkdir(parents=True, exist_ok=True)
    outfile = outdir / f"gp100-replay-{args.bus}.bin"
    outfile.write_bytes(image)
    report.update({
        "bus": args.bus,
        "surface_file": str(args.surface),
        "surface_sha256": hashlib.sha256(surface).hexdigest(),
        "emitted_dir": args.emitted,
        "bodies_dir": args.bodies,
        "rom": args.rom,
        "rom_sha256": (hashlib.sha256(Path(args.rom).read_bytes()).hexdigest() if args.rom and Path(args.rom).exists() else None),
        "allow_stubs": args.allow_stubs,
        "output": str(outfile),
    })
    report_dir = Path(args.report_dir) if args.report_dir else default_report_dir(outdir)
    report_dir.mkdir(parents=True, exist_ok=True)
    report_file = report_dir / f"gp100-replay-{args.bus}.report.json"
    report_file.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    for w in report["warnings"]:
        print("WARNING:", w)
    for e in report["entries"]:
        for w in e["warnings"]:
            print(f"  #{e['stock']}: {w}")
    print(f"WROTE {outfile} ({len(image)} B, sha256={report['sha256']}) and {report_file}")
    print(f"  records: {len(report['entries'])}; stubs={report['stubs']}; "
          f"all_zero_members={report['all_zero_members']}; emitted_mismatches={report['emitted_mismatches']}")
    if report["stubs"]:
        print("  WARNING: image contains RPC body STUBS — do NOT install on hardware until real bodies are obtained!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
