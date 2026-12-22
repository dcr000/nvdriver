#!/usr/bin/env python3
"""Offline data build for gp100_ladder.rs / gp100_operating_point.rs / gp100_rtos.rs
from the stock 580 measurement windows on P100 0000:02:00.0 and 0000:03:00.0.

Usage:
  python3 build_ladder_data.py --dir <OUT_162930> [--extra <OUT_161337> ...] [--out DIR]
  python3 build_ladder_data.py --selftest

Version 3 (after window 20261220-162930):
- CLK SET / VOLT SET are extracted not only from kind="request" but also from kind="reply" with
  unit=0x0d,function=0x0b (and 0x0e/0x02): in window 162930 sniffer v3 more often saw the PMU reply
  (flags=0x10), whose payload carries the same count/clocks/rails as the request (verified by
  comparing request/reply with the same seq). The reply file is read from <card>/<file>.
- Multiple --extra (e.g. 161337): for #41 and CLK SET requests/replies (for 161337 —
  requests only plus the fallback queue/*.bin scan, since v1 did not decode CLK SET replies).
- evaluated_difference as in the code: range[1][0] - range[0][0] (not high-high).
- ladder_fits_check: checks every #41 reply against gp100_ladder::ladder_fits logic
  (cap_low..=cap, top=1125000, own in [low-50000, high+37500], diff ±8 from ladder_uv).
- rungs are marked ramp=True (transient 835/860/885 with first-point clocks): they must not
  be included in the LADDER patch (the author's LADDER_01/02 do not have them); the plan goes by 0/top/high.
- stage2_2657_present: whether the GPC=2657000 rung exists (for PlanTop::Stock); otherwise only
  PlanTop::StageOne (gp100_pmu_plan_top=1) or climb without perf.

Version 4 (after window 20261220-164541):
- --extra includes all points (both request and reply: in 162930/164541 reply carries the same
  count/clocks/rails as the request; deduped by words/time in collect_clk_points);
- plan_top_khz (stage 1) — top stable rung >= 2 GHz, except PLAN_STAGE2_KHZ
  (2657); with 2657 present on 03, plan_top=2379000, stage2_2657_present=True;
- ladder_complete_for_stock_plan = stage2_2657_present and plan_top_khz is not None;
- outer_limit_uv_from_target — max target + 3 steps (for 03: 818750; candidate 843750
  remains as in the branch), second_point_uv — marker/readback only (no CLK SET 1037);
- ladder_fits_check and ramp filter unchanged; selftest is synthetic (without 2657).

Version 5 (after window 20261220-171316):
- fallback scan of queue/*.bin for CLK SET (unit 0x0D fn 0x0B), same as for #41: the sniffer's
  points.jsonl writes only requests, reply elements (flags=0x10) live in queue/*.bin; in v6
  on 02 the 2657 rung (clocks 2657/2607/2556/2379, target 812.5/812.5) exists only in reply
  reload1 (seq 37, index 1). The scan covers all *.bin files and is deduped against events.
- transient (ramp) points: besides GPC<2000 with first-point clocks, single
  (recorded=1) reply points >2000 are marked: other domains match a higher rung
  (2632 -> 2657) or target = lower rung target + 1 step (2455: 750000 = 743750+6250)
  when a higher rung exists; they are not included in LADDER.
- regs/smi for readback/idle are collected from the main window and all --extra (in v6 sample/
  is empty, so readback max 818.75 and idle PWM come from 164541/162930/161337).
"""
import argparse
import json
import re
import struct
import sys
from collections import Counter, defaultdict
from pathlib import Path

STEP_UV = 6250
EVAL_CAP_UV = 1_068_750
EVAL_TOP_UV = 1_125_000
EVAL_WARM_UV = 8 * STEP_UV   # 50 000 uV
EVAL_COLD_UV = 6 * STEP_UV   # 37 500 uV
EVAL_CAP_WARM_UV = 16 * STEP_UV  # 100 000 uV
EVAL_DIFF_TOL = 8
FIRST_KHZ = {"0x1000": 810_000, "0x4000": 1_544_000, "0x2000": 1_544_000, "0x8000": 1_670_000}
SECOND_KHZ = {"0x1000": 1_037_000, "0x4000": 1_544_000, "0x2000": 1_544_000, "0x8000": 1_670_000}
DOMAIN_ORDER = ["0x1000", "0x4000", "0x2000", "0x8000"]
PLAN_TOP_KHZ = 2_531_000
PLAN_STAGE2_KHZ = 2_657_000
PLAN_MARGIN_STEPS = 2
SMI_TO_GPC2_KHZ = {405: 810_000, 1189: 2_379_000, 1328: 2_657_000}
OUTER_LIMIT_CANDIDATE_UV = 843_750  # same as 01/02 (max target 825 + 3 steps) and 19.12 readback 843.75


def load_jsonl(path):
    if not path.exists():
        return []
    out = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line:
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return out


def parse_num(text):
    if text is None:
        return None
    t = str(text).strip().replace(",", ".")
    tok = t.split()[0] if t.split() else ""
    try:
        return float(tok)
    except ValueError:
        return None


def parse_smi_rows(smi_records, bus):
    rows = []
    for rec in smi_records:
        t = rec.get("t")
        for row in rec.get("rows", []):
            fields = [f.strip() for f in row.split(",")]
            if len(fields) < 3 or bus not in fields[1].lower():
                continue
            if len(fields) >= 10:
                graphics, memory, video = parse_num(fields[4]), parse_num(fields[5]), parse_num(fields[6])
                power, temp, util = parse_num(fields[7]), parse_num(fields[8]), parse_num(fields[9])
                pstate = fields[3]
            else:
                mhz, temp, pstate, power, util = [], None, None, None, None
                for f in fields:
                    low = f.lower()
                    if low.endswith("mhz"):
                        v = parse_num(f)
                        if v is not None:
                            mhz.append(v)
                    if low.startswith("p") and len(low) <= 4 and low[1:].isdigit():
                        pstate = f
                graphics = mhz[0] if len(mhz) > 0 else None
                memory = mhz[1] if len(mhz) > 1 else None
                video = mhz[2] if len(mhz) > 2 else None
                for f in fields[4:]:
                    if f and f.replace(".", "", 1).isdigit():
                        temp = float(f)
                for f in fields:
                    if f.lower().endswith("w"):
                        power = parse_num(f)
                    if f.endswith("%"):
                        util = parse_num(f)
            rows.append({"t": t, "graphics_mhz": graphics, "memory_mhz": memory,
                         "video_mhz": video, "pstate": pstate, "temp_c": temp,
                         "power_w": power, "util": util, "raw": row})
    return rows


def nearest_temp(smi_rows, t, max_dt=600.0):
    """Nearest temperature from smi.jsonl (within max_dt s); approx if dt > 15 s."""
    if t is None:
        return {"temp_c": None, "dt_s": None, "smi_t": None, "temp_approx": None}
    best = None
    for r in smi_rows:
        if r["t"] is None or r["temp_c"] is None:
            continue
        d = abs(r["t"] - t)
        if best is None or d < best[0]:
            best = (d, r["temp_c"], r["t"])
    if best is None or best[0] > max_dt:
        return {"temp_c": None, "dt_s": None, "smi_t": None, "temp_approx": None}
    return {"temp_c": best[1], "dt_s": round(best[0], 2), "smi_t": best[2],
            "temp_approx": best[0] > 15.0}


def normalize_rails(rails):
    out = {}
    if not rails:
        return out
    if isinstance(rails, dict):
        for k, v in rails.items():
            idx = int(k)
            if idx in (0, 1) and v is not None:
                out[idx] = (int(v[0]), int(v[1]))
        return out
    for r in rails:
        idx = int(r.get("rail", -1))
        if idx in (0, 1):
            out[idx] = (int(r.get("target_uv", 0)), int(r.get("floor_uv", 0)))
    return out


def decode_clk_payload(payload):
    if len(payload) < 0xAC:
        return None
    count = payload[0x10]
    clocks = {}
    for k in range(min(count, 12)):
        at = 0x14 + k * 0x0C
        if at + 12 > len(payload):
            break
        clocks[f"0x{struct.unpack_from('<I', payload, at)[0]:x}"] = struct.unpack_from("<I", payload, at + 4)[0]
    rc = payload[0xA4]
    rails = []
    for k in range(min(rc, 8)):
        at = 0xA8 + k * 0x18
        if at + 0x0C > len(payload):
            break
        idx = payload[at]
        if idx == 0xFF:
            continue
        rails.append({"rail": idx, "target_uv": struct.unpack_from("<I", payload, at + 4)[0],
                      "floor_uv": struct.unpack_from("<I", payload, at + 8)[0]})
    if not clocks:
        return None
    # incomplete/garbage elements (e.g. 161337 03 000150-lpq-8.bin: clocks
    # [2632000, 0, 0, 0], rc=0) are dropped: 4 non-zero domains and 2 rails are required
    if len(clocks) != 4 or any(v <= 0 for v in clocks.values()) or "0x0" in clocks:
        return None
    by_rail = {r["rail"]: r for r in rails}
    if not ({0, 1} <= set(by_rail)):
        return None
    if any(r["target_uv"] <= 0 or r["floor_uv"] <= 0 or r["target_uv"] < r["floor_uv"]
           for r in rails):
        return None
    return {"kind": "clk_set", "clocks": clocks, "rails": rails}


def scan_queue_for_clk(card_dir, queue_events):
    """Fallback: search for CLK SET (unit 0x0D fn 0x0B) in raw queue/*.bin snapshots.

    The sniffer's points.jsonl writes only requests (flags == 0x1b); PMU replies (flags=0x10)
    and elements with no queue-events record are read here directly from the element file.
    """
    qdir = card_dir / "queue"
    if not qdir.is_dir():
        return []
    fmap, _ = _event_file_map(queue_events)
    hits = []
    for path in sorted(qdir.glob("*.bin")):
        if "msgq" in path.name:
            continue
        data = path.read_bytes()
        if len(data) < 0x100:
            continue
        if data[0x15] != 0x0D or data[0x16] != 0x0B:
            continue
        dec = decode_clk_payload(data[0x14:])
        if not dec or not dec.get("clocks"):
            continue
        m = re.search(r"-(hpq|lpq)-(\d+)\.bin$", path.name)
        if not m:
            continue
        si, ev = fmap.get(path.name, (None, {}))
        hits.append({"t": ev.get("t"), "queue": ev.get("queue", m.group(1)),
                     "index": ev.get("index", int(m.group(2))),
                     "seq": data[0x0B], "source": "queue-scan",
                     "clocks": dec["clocks"], "rails": dec["rails"],
                     "file": path.name, "event_kind": ev.get("kind")})
    return hits


def collect_clk_points(card_dir, queue_events):
    """CLK SET from requests, reply elements (payload in file), and the queue/*.bin fallback scan."""
    points = []
    seen = set()

    def add(t, queue, index, seq, source, clocks, rails):
        key = (queue, index, seq, tuple(sorted(clocks.items())),
               tuple(sorted((r["rail"], r["target_uv"], r["floor_uv"]) for r in rails)))
        if key in seen:
            return
        seen.add(key)
        points.append({"t": t, "queue": queue, "index": index, "seq": seq, "source": source,
                       "clocks": clocks, "rails": rails})

    for ev in sorted(queue_events, key=lambda e: e.get("t") or 0.0):
        kind = ev.get("kind")
        if kind == "request" and ev.get("decoded") and ev["decoded"].get("kind") == "clk_set":
            d = ev["decoded"]
            add(ev.get("t"), ev.get("queue"), ev.get("index"), ev.get("seq"), "request",
                d.get("clocks") or {}, d.get("rails") or [])
        elif (kind == "reply" and ev.get("unit") == 0x0D and ev.get("function") == 0x0B
              and ev.get("file")):
            f = card_dir / ev["file"]
            if not f.exists():
                continue
            data = f.read_bytes()
            if len(data) < 0x100:
                continue
            dec = decode_clk_payload(data[0x14:])
            if dec:
                add(ev.get("t"), ev.get("queue"), ev.get("index"), ev.get("seq"), "reply",
                    dec["clocks"], dec["rails"])
    for p in scan_queue_for_clk(card_dir, queue_events):
        add(p["t"], p["queue"], p["index"], p["seq"], p["source"], p["clocks"], p["rails"])
    return points


def words_valid(w):
    return (len(w) == 6 and w[0] == w[3] and 900_000 <= w[0] <= EVAL_CAP_UV
            and w[2] == EVAL_TOP_UV and w[5] == EVAL_TOP_UV
            and 300_000 <= w[1] <= 900_000 and 300_000 <= w[4] <= 900_000)


def _event_file_map(queue_events):
    segs, cur = [], []
    for e in queue_events:
        t = e.get("t") or 0.0
        if cur and t - (cur[-1].get("t") or 0.0) > 3.0:
            segs.append(cur)
            cur = []
        cur.append(e)
    if cur:
        segs.append(cur)
    last = {}
    for si, seg in enumerate(segs):
        for e in seg:
            f = e.get("file")
            if f:
                last[Path(f).name] = (si, e)
    return last, len(segs)


def scan_queue_for_hash41(card_dir, queue_events):
    """Fallback: search for a #41 reply in raw queue/*.bin snapshots (6 words at offset 0x24)."""
    qdir = card_dir / "queue"
    if not qdir.is_dir():
        return []
    fmap, _ = _event_file_map(queue_events)
    hits = []
    for path in sorted(qdir.glob("*.bin")):
        if "msgq" in path.name:
            continue
        data = path.read_bytes()
        if len(data) < 0x3C:
            continue
        candidates = []
        w24 = [struct.unpack_from("<I", data, 0x24 + 4 * k)[0] for k in range(6)]
        if words_valid(w24):
            candidates.append((0x24, w24))
        else:
            for off in range(0, len(data) - 0x18, 4):
                w = [struct.unpack_from("<I", data, off + 4 * k)[0] for k in range(6)]
                if words_valid(w):
                    candidates.append((off, w))
                    break
        for off, w in candidates:
            si, ev = fmap.get(path.name, (None, {}))
            hits.append({"t": ev.get("t"), "bdf": ev.get("bdf"), "source_file": path.name,
                         "offset": off, "seg": si, "event_kind": ev.get("kind"),
                         "words": w, "own": [w[1], w[4]], "difference": w[4] - w[1],
                         "valid": True, "source": "queue-scan"})
    return hits


def collect_hash41(card_dir, queue_events, extra_dirs):
    """Collect #41 from hash41.jsonl + queue scan of the main and extra windows; dedupe."""
    all_recs = []
    sources = []
    for root in [card_dir] + [d / card_dir.name for d in extra_dirs]:
        if not root.is_dir():
            continue
        ev = load_jsonl(root / "queue-events.jsonl")
        h = load_jsonl(root / "hash41.jsonl")
        use = [r for r in h if r.get("valid", True) and words_valid([int(x) for x in r.get("words", [])])]
        src = "hash41.jsonl"
        if not use:
            use = scan_queue_for_hash41(root, ev)
            src = "queue-scan"
        for r in use:
            r = dict(r)
            r.setdefault("source", src)
            r["window"] = root.parent.name if root.parent != card_dir.parent else root.parent.name
            r["window_dir"] = str(root.parent)
            all_recs.append(r)
        sources.append((root.parent.name, src, len(use)))
    # Even if hash41.jsonl produced records, still pick up missed ones from the queue scan (different starts)
    uniq = {}
    for r in all_recs:
        w = tuple(int(x) for x in r["words"])
        key = (r.get("window_dir"), round(r.get("t") or 0.0, 3), w)
        uniq[key] = r
    # dedupe across windows by words+time (in case of duplicates)
    final = []
    seen2 = set()
    for r in sorted(uniq.values(), key=lambda x: x.get("t") or 0.0):
        k2 = (round(r.get("t") or 0.0, 3), tuple(int(x) for x in r["words"]))
        if k2 in seen2:
            continue
        seen2.add(k2)
        final.append(r)
    return final, sources


def evaluate_hash41(records, smi_rows):
    vals = []
    seen = set()
    for r in records:
        words = r.get("words")
        if not words or len(words) != 6:
            continue
        w = [int(x) for x in words]
        if not words_valid(w):
            continue
        key = (round(r.get("t") or 0.0, 3), tuple(w))
        if key in seen:
            continue
        seen.add(key)
        temp = nearest_temp(smi_rows, r.get("t"))
        vals.append({"t": r.get("t"), "words": w, "own": [w[1], w[4]],
                     "difference": w[4] - w[1], "source_file": r.get("source_file"),
                     "event_kind": r.get("event_kind"), "source": r.get("source"),
                     "window_dir": r.get("window_dir"),
                     "cap_uv": w[0], "top_uv": w[2], **temp})
    if not vals:
        return None
    diffs = [v["difference"] for v in vals]
    range0 = [min(v["own"][0] for v in vals), max(v["own"][0] for v in vals)]
    range1 = [min(v["own"][1] for v in vals), max(v["own"][1] for v in vals)]
    # evaluated_difference in gp100_ladder.rs: range[1][0] - range[0][0] (low rail1 - low rail0)
    ladder_diff = range1[0] - range0[0]
    deviation = max(abs(d - ladder_diff) for d in diffs)
    return {
        "records": vals, "count": len(vals),
        "own_range": [range0, range1],
        "ladder_difference_uv": ladder_diff,
        "difference_values": sorted(set(diffs)),
        "difference_all_within_tolerance": deviation <= EVAL_DIFF_TOL,
        "difference_max_deviation_uv": deviation,
        "cap_values": sorted({v["cap_uv"] for v in vals}),
        "top_values": sorted({v["top_uv"] for v in vals}),
        "temperatures_c": sorted({v["temp_c"] for v in vals
                                  if v["temp_c"] is not None and not v.get("temp_approx")}),
        "temperatures_approx_c": sorted({v["temp_c"] for v in vals
                                         if v["temp_c"] is not None and v.get("temp_approx")}),
        "all_cold_cap": all(v["cap_uv"] == EVAL_CAP_UV for v in vals),
    }


def ladder_fits_check(h, rec):
    """gp100_ladder::ladder_fits logic for one #41 reply and the range from h."""
    w = [int(x) for x in rec["words"]]
    cap_low = EVAL_CAP_UV - EVAL_CAP_WARM_UV
    errs = []
    for rail in (0, 1):
        tri = w[3 * rail:3 * rail + 3]
        if not (cap_low <= tri[0] <= EVAL_CAP_UV) or tri[0] != w[0]:
            errs.append(f"rail{rail}: cap {tri[0]}")
        if tri[2] != EVAL_TOP_UV:
            errs.append(f"rail{rail}: top {tri[2]}")
        low, high = h["own_range"][rail]
        if not (low - EVAL_WARM_UV <= tri[1] <= high + EVAL_COLD_UV):
            errs.append(f"rail{rail}: own {tri[1]} outside [{low - EVAL_WARM_UV}, {high + EVAL_COLD_UV}]")
    diff = w[4] - w[1]
    if abs(diff - h["ladder_difference_uv"]) > EVAL_DIFF_TOL:
        errs.append(f"difference {diff} vs {h['ladder_difference_uv']}")
    return errs


def ladder_fits_summary(hash41):
    """ladder_fits_check over every #41 reply (hash41: evaluate_hash41's result or None)."""
    fits = []
    for rec in hash41["records"] if hash41 else []:
        errs = ladder_fits_check(hash41, rec)
        fits.append({"t": rec["t"], "words": rec["words"], "ok": not errs, "errors": errs})
    return {"all_ok": all(f["ok"] for f in fits) if fits else None, "records": fits}


def readback_summary(regs):
    states = defaultdict(lambda: {"count": 0, "vid_mv": None, "pwm_mv": None})
    max_vid = max_pwm = max_duty = None
    for r in regs:
        try:
            pwm, vid, naf = r["pwm"], r["vid"], r["nafll"]
            key = (int(naf["GPC"]["ndiv"]), int(naf["XBAR"]["ndiv"]), int(naf["SYS"]["ndiv"]),
                   int(vid["code"]), int(pwm["duty"]))
            st = states[key]
            st["count"] += 1
            st["vid_mv"], st["pwm_mv"] = vid["mv"], pwm["mv"]
            vm, pm = float(vid["mv"]), float(pwm["mv"])
            max_vid = vm if max_vid is None or vm > max_vid else max_vid
            max_pwm = pm if max_pwm is None or pm > max_pwm else max_pwm
            max_duty = int(pwm["duty"]) if max_duty is None or int(pwm["duty"]) > max_duty else max_duty
        except (KeyError, TypeError, ValueError):
            continue
    lst = []
    for (gpc, xbar, sys_, code, duty), st in sorted(states.items(), key=lambda kv: kv[0][0]):
        lst.append({"gpc_ndiv": gpc, "xbar_ndiv": xbar, "sys_ndiv": sys_,
                    "vid_code": code, "vid_mv": st["vid_mv"],
                    "pwm_duty": duty, "pwm_mv": st["pwm_mv"], "samples": st["count"]})
    vals = [x for x in (max_vid, max_pwm) if x is not None]
    return {"states": lst, "max_vid_mv": max_vid, "max_pwm_mv": max_pwm,
            "max_pwm_duty": max_duty,
            "max_readback_uv": int(round(max(vals) * 1000)) if vals else None}


def parse_window_log(path):
    info = {"ac": {}, "lgc": {}, "reload_fail": False}
    if not path.exists():
        return info
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        for sm in ("1328", "1189", "810", "1037"):
            if f"-ac 715,{sm} rc=0" in line or f"-ac 715,{sm} accepted" in line:
                info["ac"][sm] = "rc=0"
            elif f"-ac 715,{sm} rejected" in line:
                info["ac"][sm] = "rejected"
        if "Setting locked GPU clocks is not supported" in line:
            info["lgc"]["supported"] = False
        if "\u0441\u0442\u043e\u043a \u043d\u0435 \u0432\u044b\u0433\u0440\u0443\u0437\u0438\u043b\u0441\u044f" in line:  # Russian log line in window.log
            info["reload_fail"] = True
    return info


def analyze_card(card_dir, sample_dir, bus, root, extra_dirs, smi_rows_all):
    queue_events = load_jsonl(card_dir / "queue-events.jsonl")
    points_raw = collect_clk_points(card_dir, queue_events)
    for extra in extra_dirs:
        ecard = extra / bus
        if not ecard.is_dir():
            continue
        eev = load_jsonl(ecard / "queue-events.jsonl")
        for p in collect_clk_points(ecard, eev):
            p = dict(p)
            p["extra_dir"] = str(extra)
            points_raw.append(p)
    # dedupe by (clocks, rails, seq): request+reply of one request and repeats across windows
    uniq = {}
    for p in points_raw:
        k = (p["seq"], tuple(sorted(p["clocks"].items())),
             tuple(sorted((r["rail"], r["target_uv"], r["floor_uv"]) for r in p["rails"])))
        if k not in uniq:
            uniq[k] = p
    points = list(uniq.values())
    # rails: 810 points include a variant without the raised rail1 (706250/706250):
    # keep all, rung.stock_uv = max per rail (same as the author).
    smi_rows = smi_rows_all
    regs = []
    for d in [root] + extra_dirs:
        regs += [r for r in load_jsonl(d / "sample" / "regs.jsonl")
                 if bus in str(r.get("bdf", "")).lower()]
    surface_meta = {}
    sp = card_dir / f"surface-{bus}.json"
    if sp.exists():
        try:
            surface_meta = json.loads(sp.read_text())
        except json.JSONDecodeError:
            pass
    hash41_raw, h41_sources = collect_hash41(card_dir, queue_events, extra_dirs)
    hash41 = evaluate_hash41(hash41_raw, smi_rows_all)
    result = {
        "bus": bus, "surface": surface_meta,
        "windows": [root.name] + [d.name for d in extra_dirs],
        "points": points,
        "hash41_sources": h41_sources,
        "hash41": hash41,
        "ladder_fits": ladder_fits_summary(hash41),
        "smi_samples": len(smi_rows), "regs_samples": len(regs),
        "window": parse_window_log(root / "window.log"),
        "warnings": [],
    }
    warnings = result["warnings"]
    if not points:
        warnings.append("no CLK SET points")
        return result

    first_candidates = [p for p in points if p["clocks"] == FIRST_KHZ]
    first = None
    first_modes = {}
    if first_candidates:
        def rails_key(p):
            nr = normalize_rails(p["rails"])
            return (nr.get(0, (0, 0))[0], nr.get(1, (0, 0))[0]) if len(nr) == 2 else (0, 0)
        cnt = Counter(rails_key(p) for p in first_candidates)
        first_modes = {f"{k[0]}/{k[1]}": v for k, v in cnt.items()}
        best_key = sorted(cnt.items(), key=lambda kv: (-kv[1], kv[0][1]))[0][0]
        first = next(p for p in first_candidates if rails_key(p) == best_key)
    second = next((p for p in points if p["clocks"] == SECOND_KHZ), None)
    by_gpc = defaultdict(list)
    for p in points:
        gpc = p["clocks"].get("0x1000")
        if gpc:
            by_gpc[gpc].append(p)
    rungs, running = [], [0, 0]
    for gpc in sorted(by_gpc):
        ps = by_gpc[gpc]
        combo_counts = Counter(tuple(p["clocks"].get(d, 0) for d in DOMAIN_ORDER) for p in ps)
        best_combo = sorted(combo_counts.items(), key=lambda kv: (-kv[1], sum(kv[0][1:])))[0][0]
        exact = [p for p in ps if tuple(p["clocks"].get(d, 0) for d in DOMAIN_ORDER) == best_combo]
        rails_all = [normalize_rails(p["rails"]) for p in exact]
        rails_all = [r for r in rails_all if len(r) == 2]
        if not rails_all:
            continue
        stock_uv = [max(r[0][0] for r in rails_all), max(r[1][0] for r in rails_all)]
        floors = [[min(r[0][1] for r in rails_all), min(r[1][1] for r in rails_all)],
                  [max(r[0][1] for r in rails_all), max(r[1][1] for r in rails_all)]]
        running = [max(running[0], stock_uv[0]), max(running[1], stock_uv[1])]
        # transition point: GPC between 810 and 2000 MHz, other domains as in the first point
        ramp = (810_000 < gpc < 2_000_000
                and list(best_combo)[1:] == [FIRST_KHZ["0x4000"], FIRST_KHZ["0x2000"], FIRST_KHZ["0x8000"]])
        rungs.append({"clocks": list(best_combo), "stock_uv": stock_uv,
                      "target_uv": list(running), "recorded": len(exact),
                      "ramp": ramp,
                      "floors_seen": floors,
                      "sources": dict(Counter(p.get("source", "?") for p in exact))})

    # transition points above 2000 MHz: single record (recorded=1), other domains
    # match a higher rung (only GPC steps: 2632 -> 2657), or target =
    # lower rung target + 1 step when a higher rung exists (2455: 750000 = 743750+6250)
    stable_candidates = [r for r in rungs if not r["ramp"]]
    for r in rungs:
        if r["ramp"] or r["clocks"][0] <= 2_000_000 or r["recorded"] != 1:
            continue
        others = tuple(r["clocks"][1:])
        same_others_higher = any(
            o is not r and o["clocks"][0] > r["clocks"][0] and tuple(o["clocks"][1:]) == others
            for o in stable_candidates)
        lower = [o for o in stable_candidates if o is not r and o["clocks"][0] < r["clocks"][0]]
        higher = [o for o in stable_candidates if o is not r and o["clocks"][0] > r["clocks"][0]]
        one_step_from_lower = any(
            r["target_uv"][0] == o["target_uv"][0] + STEP_UV for o in lower)
        if same_others_higher or (one_step_from_lower and higher):
            r["ramp"] = True
            r["ramp_reason"] = ("same_domains_as_higher" if same_others_higher
                                else "one_step_above_lower")

    stage2_present = any(r["clocks"][0] == PLAN_STAGE2_KHZ for r in rungs)
    stable_rungs = [r for r in rungs if not r["ramp"]]
    # stage1 (plan_top_khz) — top rung below stage2=2657000 (like 01/02: 2379000)
    upper_stable = [r for r in stable_rungs
                    if r["clocks"][0] >= 2_000_000 and r["clocks"][0] != PLAN_STAGE2_KHZ]
    plan_top_khz = max((r["clocks"][0] for r in upper_stable), default=None)

    load_rows = [r for r in smi_rows if r["graphics_mhz"] is not None and r["graphics_mhz"] >= 1000]
    load_gfx = Counter(int(r["graphics_mhz"]) for r in load_rows)
    observed_top_khz = None
    if load_gfx:
        top_mhz = load_gfx.most_common(1)[0][0]
        observed_top_khz = SMI_TO_GPC2_KHZ.get(top_mhz, top_mhz * 2000)
    if not stage2_present:
        warnings.append("no GPC=2657000 rung: PlanTop::Stock (stage2) unavailable; "
                        "only PlanTop::StageOne (gp100_pmu_plan_top=1) or climb without perf is possible")
    else:
        r2657 = next(r for r in stable_rungs if r["clocks"][0] == PLAN_STAGE2_KHZ)
        warnings.append(f"GPC=2657000 rung present: clocks={r2657['clocks']}, stock_uv={r2657['stock_uv']} "
                        f"(recorded={r2657['recorded']}) -> PlanTop::Stock possible with outer_limit >= {r2657['stock_uv'][0] + PLAN_MARGIN_STEPS * STEP_UV}")
    if plan_top_khz is None:
        warnings.append("plan_top_khz not determined from CLK SET (no upper stable rungs)")

    max_target = max((max(r["target_uv"]) for r in stable_rungs), default=0)
    outer_from_target = (max_target + 3 * STEP_UV) if max_target >= 800_000 else None
    if outer_from_target is None:
        warnings.append(f"outer_limit not derivable from max CLK SET target (max target {max_target}); "
                        f"candidate {OUTER_LIMIT_CANDIDATE_UV} — by analogy with 01/02 and 19.12 readback 843.75, not measured")

    first_uv = None
    if first:
        nr = normalize_rails(first["rails"])
        if len(nr) == 2:
            first_uv = [nr[0][0], nr[1][0]]
    second_uv = None
    if second:
        nr = normalize_rails(second["rails"])
        if len(nr) == 2:
            second_uv = [nr[0][0], nr[1][0]]
    duty_cap = ((first_uv[1] - 300_000) // STEP_UV) if first_uv else None
    rb = readback_summary(regs)
    idle_states = [s for s in rb["states"] if s["gpc_ndiv"] == 32]
    idle_state = max(idle_states, key=lambda s: s["samples"]) if idle_states else None
    result.update({
        "first_point_uv": first_uv,
        "first_point_candidates": first_modes,
        "second_point_uv": second_uv,
        "second_point_found": second is not None,
        "rungs": rungs,
        "rungs_stable": stable_rungs,
        "plan_top_khz": plan_top_khz,
        "plan_top_khz_observed_smi": observed_top_khz,
        "plan_top_counts_smi_mhz": dict(load_gfx),
        "stage2_2657_present": stage2_present,
        "ladder_complete_for_stock_plan": bool(stage2_present and plan_top_khz is not None),
        "max_target_uv": max_target,
        "outer_limit_uv_from_target": outer_from_target,
        "outer_limit_uv_candidate": OUTER_LIMIT_CANDIDATE_UV,
        "readback": rb,
        "duty_cap_from_first": duty_cap,
        "duty_cap_observed_idle_pwm": idle_state["pwm_duty"] if idle_state else None,
        "first_point_matches_readback": bool(
            first_uv is not None and idle_state is not None
            and abs(idle_state["vid_mv"] * 1000 - first_uv[0]) <= 6250
            and abs(idle_state["pwm_mv"] * 1000 - first_uv[1]) <= 1),
    })
    if not second:
        warnings.append("second_point_uv (1037 MHz) not found in CLK SET; readback at -ac 715,1037: "
                        "see readback states")
    ramp_gpcs = [r["clocks"][0] for r in rungs if r["ramp"]]
    if ramp_gpcs:
        warnings.append(f"transition (ramp) points GPC={ramp_gpcs} must not be included in LADDER")
    return result


# Every name rust_snippets can return: one file rust/<bus>_<name>.txt each.
SNIPPETS = ("first_point_uv", "duty_cap", "evaluated_range", "ladder", "todos")


def write_snippets(rust_dir, bus, snippets):
    """Write this build's snippets of one bus and remove those of an earlier build that this
    one did not produce (all of them for a card with no data); other files are left alone."""
    assert set(snippets) <= set(SNIPPETS), sorted(snippets)
    for name in SNIPPETS:
        path = rust_dir / f"{bus}_{name}.txt"
        if name in snippets:
            path.write_text(snippets[name] + "\n", encoding="utf-8")
        else:
            path.unlink(missing_ok=True)


def rust_snippets(result):
    bus = result["bus"]
    wins = "+".join(result.get("windows") or ["161337", "162930"])
    out = {}
    if result.get("first_point_uv"):
        fp = result["first_point_uv"]
        out["first_point_uv"] = (
            f"// card {bus}:00.0, CLK SET 810/1544/1544/1670 ({wins}; "
            f"matches VID/PWM idle={result.get('first_point_matches_readback')})\n"
            f"(0, 0x{bus}, 0, 0) => [{fp[0]}, {fp[1]}],")
    if result.get("duty_cap_from_first") is not None:
        out["duty_cap"] = (
            f"// card {bus}:00.0: from first_point_uv[1], idle PWM duty={result.get('duty_cap_observed_idle_pwm')}\n"
            f"(0, 0x{bus}, 0, 0) => {result['duty_cap_from_first']},")
    if result.get("hash41"):
        h = result["hash41"]
        rng = h["own_range"]
        temps = h["temperatures_c"]
        tapprox = h.get("temperatures_approx_c") or []
        out["evaluated_range"] = (
            f"// card {bus}:00.0, #41: {h['count']} replies ({wins}), "
            f"T={temps} C" + (f" (approx {tapprox} C)" if tapprox else "")
            + f", cap={h['cap_values']}, top={h['top_values']}\n"
            f"// own_range={rng}; evaluated_difference=range[1][0]-range[0][0]={h['ladder_difference_uv']} uV, "
            f"differences={h['difference_values']} (deviation {h['difference_max_deviation_uv']} <= {EVAL_DIFF_TOL}), "
            f"ladder_fits_all_ok={result['ladder_fits']['all_ok']}\n"
            f"(0, 0x{bus}, 0, 0) => Some([[{rng[0][0]}, {rng[0][1]}], [{rng[1][0]}, {rng[1][1]}]]),")
    stable = result.get("rungs_stable") or []
    if stable:
        lines = [f"// card {bus}:00.0 — LADDER (stable rungs; ramp points excluded):"]
        lines.append(f"pub const LADDER_{bus.upper()}: [Rung; {len(stable)}] = [")
        for r in stable:
            c = ", ".join(f"{v:_}" for v in r["clocks"])
            s = ", ".join(f"{v:_}" for v in r["stock_uv"])
            t = ", ".join(f"{v:_}" for v in r["target_uv"])
            lines.append(f"    rung([{c}], [{s}], [{t}], {r['recorded']}),")
        lines.append("];")
        if not result.get("stage2_2657_present"):
            lines.append(f"// WARNING: GPC={PLAN_STAGE2_KHZ} rung missing -> PlanTop::Stock plan()=None.")
        out["ladder"] = "\n".join(lines)
    todos = []
    if result.get("plan_top_khz"):
        todos.append(f"plan_top_khz = {result['plan_top_khz']} (from CLK SET; observed smi="
                     f"{result.get('plan_top_khz_observed_smi')}, counts {result.get('plan_top_counts_smi_mhz')})")
    else:
        todos.append(f"plan_top_khz: not found in CLK SET; observed smi={result.get('plan_top_khz_observed_smi')}")
    if result.get("outer_limit_uv_from_target"):
        todos.append(f"outer_limit_uv: derived {result['outer_limit_uv_from_target']} (max target + 3 steps); "
                     f"candidate/in branch {result.get('outer_limit_uv_candidate')} (like 01/02; "
                     f"readback max {result.get('readback', {}).get('max_readback_uv')} uV)")
    else:
        todos.append(f"outer_limit_uv: not derivable from max CLK SET target; candidate/in branch "
                     f"{result.get('outer_limit_uv_candidate')} (like 01/02; "
                     f"readback max {result.get('readback', {}).get('max_readback_uv')} uV)")
    if not result.get("second_point_uv"):
        todos.append("second_point_uv (1037 MHz) not confirmed (readback at -ac 1037 only)")
    out["todos"] = "\n".join("// TODO: " + t for t in todos)
    return out


def selftest():
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        card = root / "02"
        (card / "queue").mkdir(parents=True)
        sample = root / "sample"
        sample.mkdir()
        # reply CLK SET 810 (as in window 162930: payload in the file)
        req = bytearray(0x800)
        p = 0x14
        req[p + 1], req[p + 2], req[p + 4] = 0x0D, 0x0B, 0x10
        req[p + 0x10] = 4
        for k, (dom, khz) in enumerate([(0x1000, 810000), (0x4000, 1544000), (0x2000, 1544000), (0x8000, 1670000)]):
            struct.pack_into("<III", req, p + 0x14 + k * 0xC, dom, khz, 0)
        req[p + 0xA4] = 2
        for k, (tgt) in enumerate([706250, 712500]):
            a = p + 0xA8 + k * 0x18
            req[a] = k
            struct.pack_into("<II", req, a + 4, tgt, tgt)
        (card / "queue").mkdir(exist_ok=True)
        (card / "queue" / "load-02-000001-lpq-2.bin").write_bytes(bytes(req))
        # reply CLK SET 2379
        req2 = bytearray(0x800)
        req2[p + 1], req2[p + 2], req2[p + 4] = 0x0D, 0x0B, 0x10
        req2[p + 0x10] = 4
        for k, (dom, khz) in enumerate([(0x1000, 2379000), (0x4000, 2354000), (0x2000, 2303000), (0x8000, 2126000)]):
            struct.pack_into("<III", req2, p + 0x14 + k * 0xC, dom, khz, 0)
        req2[p + 0xA4] = 2
        for k, (tgt) in enumerate([743750, 743750]):
            a = p + 0xA8 + k * 0x18
            req2[a] = k
            struct.pack_into("<II", req2, a + 4, tgt, tgt)
        (card / "queue" / "load-02-000002-lpq-3.bin").write_bytes(bytes(req2))
        events = [
            {"t": 2.0, "kind": "reply", "queue": "lpq", "index": 2, "seq": 21,
             "unit": 0x0D, "function": 0x0B, "file": "queue/load-02-000001-lpq-2.bin"},
            {"t": 3.0, "kind": "reply", "queue": "lpq", "index": 3, "seq": 22,
             "unit": 0x0D, "function": 0x0B, "file": "queue/load-02-000002-lpq-3.bin"},
            {"t": 2.5, "kind": "evaluated", "queue": "lpq", "index": 6, "seq": 41,
             "words": [EVAL_CAP_UV, 700100, EVAL_TOP_UV, EVAL_CAP_UV, 705100, EVAL_TOP_UV],
             "valid": True, "file": "queue/x.bin"},
        ]
        (card / "queue-events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\n")
        (card / "hash41.jsonl").write_text(json.dumps({
            "t": 2.5, "words": [EVAL_CAP_UV, 700100, EVAL_TOP_UV, EVAL_CAP_UV, 705100, EVAL_TOP_UV],
            "valid": True}) + "\n")
        (sample / "smi.jsonl").write_text(json.dumps({
            "t": 2.0, "rows": [
                "0, 00000000:02:00.0, 0000000000001, P0, 1328 MHz, 715 MHz, 1189 MHz, 70.02 W, 32, 100 %",
                "1, 00000000:03:00.0, 0000000000002, P0, 405 MHz, 715 MHz, 835 MHz, 27.11 W, 30, 0 %"]}) + "\n")
        (sample / "regs.jsonl").write_text(json.dumps({
            "t": 2.0, "bdf": "0000:02:00.0", "pwm": {"period": 160, "duty": 66, "mv": 712.5},
            "vid": {"code": 79, "mv": 706.25},
            "nafll": {"GPC": {"ndiv": 32}, "XBAR": {"ndiv": 61}, "SYS": {"ndiv": 66}}}) + "\n")
        smi_all = parse_smi_rows(load_jsonl(sample / "smi.jsonl"), "02")
        res = analyze_card(card, sample, "02", root, [], smi_all)
        assert res["first_point_uv"] == [706250, 712500], res["first_point_uv"]
        assert res["duty_cap_from_first"] == 66
        assert res["hash41"]["own_range"] == [[700100, 700100], [705100, 705100]]
        assert res["hash41"]["ladder_difference_uv"] == 5000
        assert res["ladder_fits"]["all_ok"] is True
        gpc = sorted(r["clocks"][0] for r in res["rungs"])
        assert gpc == [810000, 2379000], gpc
        assert res["plan_top_khz"] == 2379000
        assert res["stage2_2657_present"] is False
        assert res["outer_limit_uv_from_target"] is None
        # a build with every snippet, then one that has only the #41 replies (no CLK SET
        # points) next to the same output: nothing of the first one stays
        rust = root / "out" / "rust"
        rust.mkdir(parents=True)
        (rust / "02_notes.txt").write_text("mine\n")
        write_snippets(rust, "02", rust_snippets(res))
        write_snippets(rust, "03", rust_snippets(res))
        assert len(list(rust.iterdir())) == 2 * len(SNIPPETS) + 1
        window = root / "only41"
        (window / "02").mkdir(parents=True)
        (window / "02" / "hash41.jsonl").write_text((card / "hash41.jsonl").read_text())
        assert main(["--dir", str(window), "--out", str(root / "out")]) == 0
        only = json.loads((root / "out" / "ladder_data.json").read_text())
        assert list(only) == ["02"] and only["02"]["points"] == []
        assert only["02"]["hash41"]["count"] == 1
        assert only["02"]["ladder_fits"]["all_ok"] is True
        assert sorted(p.name for p in rust.iterdir()) == [
            "02_evaluated_range.txt", "02_notes.txt", "02_todos.txt"]
        print("SELFTEST OK", json.dumps({"own_range": res["hash41"]["own_range"],
                                         "ladder_uv": res["hash41"]["ladder_difference_uv"],
                                         "rungs": gpc}))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dir", default=None)
    ap.add_argument("--extra", action="append", default=[])
    ap.add_argument("--out", default=None)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.dir:
        ap.error("--dir or --selftest")
    root = Path(args.dir)
    extra_dirs = [Path(x) for x in args.extra]
    if not root.is_dir():
        print(f"ERROR: no such directory {root}", file=sys.stderr)
        return 2
    sample_dir = root / "sample"
    out = Path(args.out) if args.out else root
    rust_dir = out / "rust"
    rust_dir.mkdir(parents=True, exist_ok=True)
    all_res = {}
    for bus in ("02", "03"):
        card = root / bus
        if not card.is_dir():
            write_snippets(rust_dir, bus, {})
            continue
        smi_all = parse_smi_rows(load_jsonl(sample_dir / "smi.jsonl"), bus)
        for extra in extra_dirs:
            ex_smi = extra / "sample" / "smi.jsonl"
            if ex_smi.exists():
                smi_all = smi_all + parse_smi_rows(load_jsonl(ex_smi), bus)
        res = analyze_card(card, sample_dir, bus, root, extra_dirs, smi_all)
        all_res[bus] = res
        write_snippets(rust_dir, bus, rust_snippets(res))
        h = res.get("hash41")
        print(f"bus {bus}: points={len(res.get('points', []))} rungs={len(res.get('rungs', []))} "
              f"stable={len(res.get('rungs_stable', []))} hash41={(h['count'] if h else 0)} "
              f"own_range={(h['own_range'] if h else None)} ladder_uv={(h['ladder_difference_uv'] if h else None)} "
              f"fits={res.get('ladder_fits', {}).get('all_ok')} "
              f"first={res.get('first_point_uv')} duty_cap={res.get('duty_cap_from_first')} "
              f"plan_top={(res.get('plan_top_khz'))} stage2_2657={res.get('stage2_2657_present')} "
              f"readback_max={res.get('readback', {}).get('max_readback_uv')}")
        for w in res.get("warnings", []):
            print(f"  WARN: {w}")
    (out / "ladder_data.json").write_text(json.dumps(all_res, indent=1, ensure_ascii=False) + "\n")
    print(f"written: {out / 'ladder_data.json'} and {rust_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
