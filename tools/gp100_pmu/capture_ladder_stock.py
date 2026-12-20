#!/usr/bin/env python3
"""DRAFT (stage 17, stock 580 measurement window on P100; not run on the server).

Read-only (root): resource1/resource0 O_RDONLY + nvidia-smi; writes nothing to BAR/registers,
only files under --out.

Modes:
  surface --bdf BDF --out DIR [--base 0x...] [--scan-timeout 30]
      Find the PMU super-surface in BAR1 (self-pointer +0x10600 and group signatures), dump surface-<bus>.bin
      and surface-<bus>.json (base, sha256, perf/member ok).
  sniff --bdf BDF --base 0x... --out DIR --duration 15 [--interval-ms 0] [--require-change]
      [--change-timeout 10] [--ready-file PATH] [--max-snapshots 5000]
      Poll HPQ/LPQ elements (surface +0x200/+0x8200, 16 x 0x800) and MSGQ (+0x10200, 16 x 0x40).
      Every element change is saved to queue/ and queue-events.jsonl; recognized:
        - CLK SET requests (unit 0x0d fn 0x0b): 4 domains + rail target/floor -> points.jsonl
        - VOLT SET/SANITY requests (0x0e fn 0x02/0x05): rail target/floor -> points.jsonl
        - CLK LOAD (0x0d fn 0x0a), VOLT_RAIL_GET (0x0e fn 0x04)
        - reply #41 (request 0x13 fn 0x0e, PMU reply over the request): 6 words at +0x10 -> hash41.jsonl
      A request has request[4]==0x1b before the PMU reply (STATUS_PRESET, pmu_fbq.rs); the reply changes the element.
      The ready-file is written after the baseline queue snapshot (so the calling script can
      reload the stock modules after the sniffer has started).
  sample --bdf BDF1,BDF2 --out DIR --duration 25 [--interval-ms 250] [--smi-interval-ms 400]
      Sample BAR0 (PWM/VID/NAFFL/HUB/clock-cache -> regs.jsonl) and nvidia-smi (-> smi.jsonl).
"""

import argparse
import hashlib
import json
import mmap
import os
import struct
import sys
import time
from pathlib import Path

SURFACE_BYTES = 0x207A00
SELF_PTR_OFFSET = 0x10600
PAGE = 0x1000
HPQ_OFFSET, LPQ_OFFSET, MSGQ_OFFSET = 0x200, 0x8200, 0x10200
COMMAND_ELEMENT, MESSAGE_ELEMENT, ELEMENTS = 0x800, 0x40, 16
REQUEST_OFFSET = 0x14
STATUS_PRESET = 0x1b
QUEUE_DUMP_BYTES = MSGQ_OFFSET - HPQ_OFFSET  # HPQ + LPQ = 0x10000

MEMBER_ENTRIES = [
    (1, 0x13, 0x1C, 0x1D1130, 0x8410), (2, 0x13, 0x1B, 0x1C0200, 0x10F30),
    (3, 0x13, 0x19, 0x1A23B0, 0x1DE50), (4, 0x13, 0x1A, 0x15A2A0, 0x48110),
    (5, 0x18, 0x2A, 0x1B6E0, 0x210), (6, 0x18, 0x26, 0x1B0D0, 0x610),
    (7, 0x18, 0x27, 0x132B0, 0x7E20), (8, 0x18, 0x28, 0x203B0, 0x3240),
    (9, 0x18, 0x29, 0x1BCF0, 0x46C0), (17, 0x0E, 0x13, 0x1E4B50, 0x810),
    (18, 0x0E, 0x12, 0x1E5770, 0xA20), (19, 0x0E, 0x14, 0x1E5360, 0x410),
    (25, 0x14, 0x22, 0x3C4B0, 0x410), (26, 0x14, 0x23, 0x394B0, 0x3000),
    (27, 0x14, 0x24, 0x3CAE0, 0x1250), (30, 0x0D, 0x01, 0x79D30, 0x3270),
    (31, 0x0D, 0x02, 0x7F3F0, 0xAF80), (32, 0x0D, 0x03, 0x79500, 0x830),
    (33, 0x0D, 0x04, 0x7EBC0, 0x830), (34, 0x0D, 0x05, 0x8A370, 0x10110),
    (37, 0x0D, 0x06, 0x7CFA0, 0x1C20), (10, 0x0C, 0x00, 0x43A60, 0x410),
]
PERF_PMGR_CLASS = {0x1D1130: 0x1C, 0x1C0200: 0x1B, 0x1A23B0: 0x19, 0x15A2A0: 0x1A,
                   0x1B6E0: 0x2A, 0x1B0D0: 0x26, 0x132B0: 0x27, 0x203B0: 0x28, 0x1BCF0: 0x29}

# BAR0 (read-only)
VID_LINES = [0xd610, 0xd614, 0xd618, 0xd628, 0xd62c, 0xd638, 0xd67c]
NAFLL = {"GPC": 0x132a00, "XBAR": 0x136400, "NVD": 0x136600, "SYS": 0x136e00}
CLK_WORDS = [0x137140, 0x137148, 0x137158, 0x137180, 0x137190, 0x137198,
             0x137270, 0x1373a0, 0x1371d0, 0x1371d4, 0x1371d8, 0x1371c8]
EVALUATED_CAP_UV = 1_068_750
EVALUATED_TOP_UV = 1_125_000


def die(msg, code=1):
    print(f"ERROR: {msg}", file=sys.stderr)
    sys.exit(code)


def u32(buf, off):
    return struct.unpack_from("<I", buf, off)[0]


def u64(buf, off):
    return struct.unpack_from("<Q", buf, off)[0]


def open_mmap(path, limit=None):
    fd = os.open(path, os.O_RDONLY | getattr(os, "O_SYNC", 0))
    size = os.fstat(fd).st_size
    if limit is not None:
        size = min(size, limit)
    mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ)
    return fd, mm, size


def surface_signature(mm, base):
    if base < 0 or base + SURFACE_BYTES > len(mm):
        return False, 0, 0, {}
    ok_self = u64(mm, base + SELF_PTR_OFFSET) == base
    perf = 0
    for off, cls in PERF_PMGR_CLASS.items():
        b = bytes(mm[base + off: base + off + 4])
        if len(b) == 4 and b[2] == cls and b[0] in (1, 2, 5):
            perf += 1
    member = 0
    for _stock, _unit, cls, off, _size in MEMBER_ENTRIES:
        b = bytes(mm[base + off: base + off + 4])
        if len(b) == 4 and b[2] == cls:
            member += 1
    details = {"self_ptr": f"0x{u64(mm, base + SELF_PTR_OFFSET):x}",
               "perf_ok": perf, "member_ok": member}
    return ok_self, perf, member, details


def find_surface(mm, vram, timeout):
    t0 = time.monotonic()
    for base in range(0, vram - SURFACE_BYTES + 1, PAGE):
        if time.monotonic() - t0 > timeout:
            return None
        if u64(mm, base + SELF_PTR_OFFSET) == base:
            ok, perf, member, _ = surface_signature(mm, base)
            if ok and perf >= 5:
                return base
    return None


def cmd_surface(args):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    bus = args.bdf.split(":")[1].lower()
    fd, mm, vram = open_mmap(f"/sys/bus/pci/devices/{args.bdf}/resource1")
    try:
        if args.base is not None:
            base = int(args.base, 0)
            ok, perf, member, details = surface_signature(mm, base)
            if not (ok and perf >= 5):
                die(f"{args.bdf}: --base 0x{base:x} not confirmed (self={ok}, perf={perf}/9)", 3)
        else:
            base = find_surface(mm, vram, args.scan_timeout)
            if base is None:
                die(f"{args.bdf}: surface not found within {args.scan_timeout} s", 3)
            ok, perf, member, details = surface_signature(mm, base)
        data = bytes(mm[base: base + SURFACE_BYTES])
        (out / f"surface-{bus}.bin").write_bytes(data)
        meta = {"bdf": args.bdf, "base": f"0x{base:x}", "sha256": hashlib.sha256(data).hexdigest(),
                "self_ptr_ok": ok, "perf_ok": perf, "member_ok": member,
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), **details}
        (out / f"surface-{bus}.json").write_text(json.dumps(meta, indent=1) + "\n")
        print(json.dumps(meta))
        return 0
    finally:
        mm.close()
        os.close(fd)


def parse_rails(buf, list_off, count):
    rails = []
    for k in range(min(count, 8)):
        at = list_off + k * 0x18
        if at + 0x0c > len(buf):
            break
        idx = buf[at]
        if idx == 0xFF:
            continue
        rails.append({"rail": idx, "target_uv": u32(buf, at + 4), "floor_uv": u32(buf, at + 8)})
    return rails


def decode_request(payload):
    """payload = request bytes (element[0x14:]). Returns a dict with kind/decoded or None."""
    unit, fn = payload[1], payload[2]
    rec = {"unit": unit, "function": fn}
    if unit == 0x0D and fn == 0x0B:
        count = payload[0x10]
        clocks = {}
        for k in range(min(count, 12)):
            at = 0x14 + k * 0x0C
            if at + 12 > len(payload):
                break
            clocks[f"0x{u32(payload, at):x}"] = u32(payload, at + 4)
        rails = parse_rails(payload, 0xA8, payload[0xA4])
        rec.update({"kind": "clk_set", "clocks": clocks, "rails": rails})
    elif unit == 0x0E and fn == 0x02:
        rec.update({"kind": "volt_set", "client": payload[0x10],
                    "rails": parse_rails(payload, 0x18, payload[0x14])})
    elif unit == 0x0E and fn == 0x05:
        rec.update({"kind": "volt_sanity", "client": payload[0x10],
                    "rails": parse_rails(payload, 0x18, payload[0x14])})
    elif unit == 0x0E and fn == 0x04:
        rec.update({"kind": "rail_get", "rail": payload[0x14]})
    elif unit == 0x0D and fn == 0x0A:
        rec.update({"kind": "clk_load", "feature": payload[0x10], "action": payload[0x14],
                    "word": u32(payload, 0x1C)})
    else:
        return None
    return rec


def looks_like_evaluated(words):
    if len(words) != 6:
        return False
    return (words[0] == words[3] and 900_000 <= words[0] <= EVALUATED_CAP_UV
            and words[2] == EVALUATED_TOP_UV and words[5] == EVALUATED_TOP_UV
            and 300_000 <= words[1] <= 900_000 and 300_000 <= words[4] <= 900_000)


# Known (unit, function) from gp100_replay.rs / gp100_operating_point.rs.
UF_KIND = {
    (0x0D, 0x0B): "clk_set",
    (0x0E, 0x02): "volt_set",
    (0x0E, 0x05): "volt_sanity",
    (0x0E, 0x04): "rail_get",
    (0x0D, 0x0A): "clk_load",
    (0x13, 0x0D): "rail_limit_eval_set",  # #40
    (0x13, 0x0E): "evaluated",            # #41
}


def decode_evaluated(payload):
    """#41: 6 u32 LE words at payload+0x10 (= element+0x24): [cap, own0, top, cap, own1, top]."""
    words = [u32(payload, 0x10 + 4 * k) for k in range(6)]
    return {"words": words, "own": [words[1], words[4]], "difference": words[4] - words[1],
            "valid": looks_like_evaluated(words)}


def cmd_sniff(args):
    """Queue sniffer (fixed on 20.12 after window 161337).

    What was wrong in the first version:
    - replies were bound to last_req by (queue,index), and unit/function were taken from last_req rather than
      from the element header el[0x15]/el[0x16]. The PMU overwrites request #41 (0x13 0x0e) with the reply
      faster than polling sees it, and the #41 reply landed in the reply branch with a foreign unit/fn
      (e.g. 0x13/0x0a) or in other -> hash41.jsonl stayed empty.
    - queue/*.bin files were numbered from 1 on every run and overwrote snapshots from previous
      runs (init / load / warm) -> added --run-id to the file name.
    - MSGQ changes were not logged.

    Now: unit/function always come from the element header (el[0x15], el[0x16]);
    unit 0x13 fn 0x0e, payload[4] != 0x1b -> reply #41 (words at payload+0x10) is written to
    hash41.jsonl with a valid field (and to queue-events as kind="evaluated").
    """
    out = Path(args.out)
    (out / "queue").mkdir(parents=True, exist_ok=True)
    base = int(args.base, 0)
    fd, mm, vram = open_mmap(f"/sys/bus/pci/devices/{args.bdf}/resource1")
    if base + MSGQ_OFFSET + ELEMENTS * MESSAGE_ELEMENT > vram:
        die(f"--base 0x{base:x} outside BAR1", 2)
    run_id = args.run_id or time.strftime("%H%M%S", time.gmtime())
    events_f = (out / "queue-events.jsonl").open("a", encoding="utf-8")
    points_f = (out / "points.jsonl").open("a", encoding="utf-8")
    hash41_f = (out / "hash41.jsonl").open("a", encoding="utf-8")

    def jlog(fh, obj):
        fh.write(json.dumps(obj, ensure_ascii=False) + "\n")
        fh.flush()

    def read_queues():
        hpq_lpq = bytes(mm[base + HPQ_OFFSET: base + MSGQ_OFFSET])
        msgq = bytes(mm[base + MSGQ_OFFSET: base + MSGQ_OFFSET + ELEMENTS * MESSAGE_ELEMENT])
        return hpq_lpq, msgq

    # wait self-pointer (with timeout)
    t0 = time.monotonic()
    while u64(mm, base + SELF_PTR_OFFSET) != base:
        if time.monotonic() - t0 > args.base_timeout:
            die(f"{args.bdf}: self-pointer at 0x{base:x} did not appear within {args.base_timeout} s", 3)
        time.sleep(0.002)

    prev_region, prev_msgq = read_queues()
    if args.ready_file:
        Path(args.ready_file).write_text(f"{time.time()}\n")
    t_start = time.monotonic()
    changed = 0
    snapshots = 0
    hash41_count = 0
    hash41_valid = 0
    msgq_changes = 0
    first_change = None
    last_req = {}  # (queue,index) -> dict
    try:
        while True:
            now = time.monotonic()
            if now - t_start >= args.duration:
                break
            if first_change is None and args.require_change and now - t_start > args.change_timeout:
                break
            region, msgq = read_queues()
            if region != prev_region or msgq != prev_msgq:
                ts = round(time.time(), 6)
                if first_change is None:
                    first_change = ts
                # MSGQ: separate log (not logged in window 161337; #41 was found in LPQ).
                if msgq != prev_msgq and any(msgq):
                    msgq_changes += 1
                    fname = f"queue/{run_id}-msgq-{msgq_changes:05d}.bin"
                    (out / fname).write_bytes(msgq)
                    jlog(events_f, {"kind": "msgq", "t": ts, "bdf": args.bdf,
                                    "head_hex": msgq[:0x40].hex(),
                                    "sha256": hashlib.sha256(msgq).hexdigest()[:16],
                                    "file": fname})
                for qname, qoff in (("hpq", 0), ("lpq", 0x8000)):
                    for idx in range(ELEMENTS):
                        a = qoff + idx * COMMAND_ELEMENT
                        el = region[a: a + COMMAND_ELEMENT]
                        pel = prev_region[a: a + COMMAND_ELEMENT]
                        if el == pel or not any(el):
                            continue
                        changed += 1
                        key = (qname, idx)
                        payload = el[REQUEST_OFFSET:]
                        unit, fn = el[0x15], el[0x16]
                        seq = el[0x0B]
                        flags = payload[4]
                        is_req = flags == STATUS_PRESET and 0 < unit < 0x30
                        rec_sig = None
                        special41 = (unit == 0x13 and fn == 0x0E)
                        if special41 and not is_req:
                            ev = decode_evaluated(payload)
                            hash41_count += 1
                            if ev["valid"]:
                                hash41_valid += 1
                            rec_sig = {"kind": "evaluated", "queue": qname, "index": idx,
                                       "t": ts, "seq": seq, "unit": unit, "function": fn,
                                       "status": payload[5], "payload4": flags, **ev}
                            jlog(hash41_f, {**rec_sig, "bdf": args.bdf,
                                            "run_id": run_id})
                        elif is_req:
                            decoded = decode_request(payload)
                            rec_sig = {"kind": "request", "queue": qname, "index": idx,
                                       "t": ts, "seq": seq, "unit": unit,
                                       "function": fn, "decoded": decoded,
                                       "kind_uf": UF_KIND.get((unit, fn), "unknown")}
                            last_req[key] = {"seq": seq, "decoded": decoded,
                                             "unit": unit, "function": fn}
                            if special41:
                                rec_sig["evaluated_mask"] = u32(payload, 0x50)
                            if decoded and decoded["kind"] in ("clk_set", "volt_set", "volt_sanity"):
                                jlog(points_f, {**rec_sig, "bdf": args.bdf})
                        elif special41:
                            # unreachable: special41 and !is_req are handled above
                            rec_sig = None
                        else:
                            lr = last_req.get(key)
                            kind_uf = UF_KIND.get((unit, fn), "unknown")
                            same = lr is not None and lr.get("seq") == seq and \
                                lr.get("unit") == unit and lr.get("function") == fn
                            if lr is not None or kind_uf != "unknown":
                                rec_sig = {"kind": "reply", "queue": qname, "index": idx,
                                           "t": ts, "seq": seq, "unit": unit,
                                           "function": fn, "status": payload[5],
                                           "payload4": flags, "decoded_for": kind_uf,
                                           "same_as_request": same}
                                if kind_uf == "rail_get":
                                    rec_sig["rail_uv"] = u32(payload, 0x10)
                                if lr is not None and lr["decoded"]:
                                    rec_sig["request_kind"] = lr["decoded"].get("kind")
                            else:
                                rec_sig = {"kind": "other", "queue": qname, "index": idx,
                                           "t": ts, "seq": seq, "unit": unit,
                                           "function": fn, "payload4": flags,
                                           "head_hex": el[:0x20].hex()}
                        if rec_sig is None:
                            rec_sig = {"kind": "other", "queue": qname, "index": idx,
                                       "t": ts, "seq": seq, "unit": unit,
                                       "function": fn, "payload4": flags,
                                       "head_hex": el[:0x20].hex()}
                        snapshots += 1
                        if snapshots <= args.max_snapshots:
                            fname = f"queue/{run_id}-{snapshots:06d}-{qname}-{idx}.bin"
                            (out / fname).write_bytes(el)
                            rec_sig["file"] = fname
                            rec_sig["sha256"] = hashlib.sha256(el).hexdigest()[:16]
                        jlog(events_f, {**rec_sig, "bdf": args.bdf, "run_id": run_id})
                prev_region, prev_msgq = region, msgq
            if args.interval_ms > 0:
                time.sleep(args.interval_ms / 1000.0)
    finally:
        summary = {"bdf": args.bdf, "base": f"0x{base:x}", "run_id": run_id,
                   "duration_s": round(time.monotonic() - t_start, 2),
                   "changed_snapshots": changed, "saved_snapshots": min(snapshots, args.max_snapshots),
                   "hash41_count": hash41_count, "hash41_valid_count": hash41_valid,
                   "msgq_changes": msgq_changes, "first_change_t": first_change}
        (out / "sniff-summary.json").write_text(json.dumps(summary, indent=1) + "\n")
        print(json.dumps(summary))
        hash41_f.close()
        points_f.close()
        events_f.close()
        mm.close()
        os.close(fd)
    if args.require_change and first_change is None:
        return 4
    return 0


def read_bar0_regs(mm, bdf):
    def r(off):
        return u32(mm, off)
    period = r(0x20348)
    duty = r(0x2034c) & 0x7f
    pwm_mv = 300.0 + 1000.0 * duty / max(period, 1)
    code = 0
    for bit, line in enumerate(VID_LINES):
        v = r(line)
        oe = (v >> 13) & 1
        lvl = ((v >> 12) & 1) ^ ((v >> 15) & 1)
        if oe and lvl:
            code |= 1 << bit
    nafll = {}
    for name, base in NAFLL.items():
        req = r(base + 0x58)
        nafll[name] = {"ctrl": r(base), "req": f"0x{req:08x}",
                       "ndiv": (req >> 4) & 0x1ff, "h44": f"0x{r(base + 0x44):08x}"}
    return {"t": round(time.time(), 6), "bdf": bdf,
            "pwm": {"period": period, "duty": duty, "mv": round(pwm_mv, 2),
                    "raw": f"0x{r(0x2034c):08x}"},
            "vid": {"code": code, "mv": round(1200.0 - 6.25 * code, 2)},
            "nafll": nafll,
            "clk": {f"0x{a:x}": f"0x{r(a):08x}" for a in CLK_WORDS}}


def smi_query():
    fields = ("index,pci.bus_id,serial,pstate,clocks.current.graphics,clocks.current.memory,"
              "clocks.current.video,power.draw,temperature.gpu,utilization.gpu")
    cmd = ["nvidia-smi", f"--query-gpu={fields}", "--format=csv,noheader"]
    try:
        import subprocess
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
        if res.returncode != 0:
            # fallback field set, verified 20.12 (nvidia-smi-stock.csv)
            fields2 = ("index,pci.bus_id,name,serial,vbios_version,pstate,"
                       "clocks.current.graphics,clocks.current.memory,power.draw,temperature.gpu")
            cmd2 = ["nvidia-smi", f"--query-gpu={fields2}", "--format=csv,noheader"]
            res = subprocess.run(cmd2, capture_output=True, text=True, timeout=8)
        return {"t": round(time.time(), 6), "rc": res.returncode,
                "rows": [l.strip() for l in res.stdout.splitlines() if l.strip()],
                "stderr": res.stderr.strip()[:200]}
    except Exception as exc:  # noqa: BLE001
        return {"t": round(time.time(), 6), "rc": -1, "rows": [], "stderr": str(exc)[:200]}


def cmd_sample(args):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    bdfs = [b.strip() for b in args.bdf.split(",") if b.strip()]
    maps = {}
    try:
        for bdf in bdfs:
            fd, mm, _ = open_mmap(f"/sys/bus/pci/devices/{bdf}/resource0", 0x1400000)
            maps[bdf] = (fd, mm)
    except OSError as exc:
        die(f"open resource0: {exc}", 2)
    regs_f = (out / "regs.jsonl").open("a", encoding="utf-8")
    smi_f = (out / "smi.jsonl").open("a", encoding="utf-8")
    t0 = time.monotonic()
    next_smi = t0
    try:
        while time.monotonic() - t0 < args.duration:
            now = time.monotonic()
            for bdf, (_fd, mm) in maps.items():
                try:
                    rec = read_bar0_regs(mm, bdf)
                    regs_f.write(json.dumps(rec) + "\n")
                except Exception as exc:  # noqa: BLE001
                    regs_f.write(json.dumps({"t": round(time.time(), 6), "bdf": bdf,
                                             "error": str(exc)}) + "\n")
            regs_f.flush()
            if now >= next_smi or args.smi_interval_ms <= 0:
                smi_f.write(json.dumps(smi_query()) + "\n")
                smi_f.flush()
                next_smi = now + max(args.smi_interval_ms, 50) / 1000.0
            time.sleep(max(args.interval_ms, 1) / 1000.0)
    finally:
        regs_f.close()
        smi_f.close()
        for fd, mm in maps.values():
            mm.close()
            os.close(fd)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="mode", required=True)

    p = sub.add_parser("surface")
    p.add_argument("--bdf", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--base", default=None)
    p.add_argument("--scan-timeout", type=float, default=30.0)
    p.set_defaults(func=cmd_surface)

    p = sub.add_parser("sniff")
    p.add_argument("--bdf", required=True)
    p.add_argument("--base", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--duration", type=float, default=15.0)
    p.add_argument("--interval-ms", type=float, default=0.0)
    p.add_argument("--base-timeout", type=float, default=5.0)
    p.add_argument("--require-change", action="store_true")
    p.add_argument("--change-timeout", type=float, default=10.0)
    p.add_argument("--ready-file", default=None)
    p.add_argument("--run-id", default=None, help="prefix for queue/<run-id>-... files")
    p.add_argument("--max-snapshots", type=int, default=20000)
    p.set_defaults(func=cmd_sniff)

    p = sub.add_parser("sample")
    p.add_argument("--bdf", required=True, help="comma-separated BDFs")
    p.add_argument("--out", required=True)
    p.add_argument("--duration", type=float, default=25.0)
    p.add_argument("--interval-ms", type=float, default=250.0)
    p.add_argument("--smi-interval-ms", type=float, default=400.0)
    p.set_defaults(func=cmd_sample)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
