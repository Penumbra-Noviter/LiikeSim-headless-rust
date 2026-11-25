#!/usr/bin/env python
"""Break halting samples and stop events down by (edge, lane).

Both the original jar capture and the Rust traj_diag dump are read with the same
geometry classifier as ``tools/flow_compare.py``, so the two columns are directly
comparable.  The purpose is to locate *where* the parking mechanism differs
(RSU disc vs ramp corridor vs acceleration lane) instead of only how much.

Input CSV columns: sim_time, vehicle_id, x, y [, speed, lane, edge].
The original capture has no speed column -- speed is derived from the frame-to-frame
displacement exactly like ``flow_compare.analyse`` (dt <= 0.5 s, d < 50 m).

Usage
-----
    python tools/halt_breakdown.py runs/orig_sock_highM/traj.csv --label ORIG
    python tools/halt_breakdown.py runs/lc/base.csv --label BASE
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

from flow_compare import RSU_CENTER, RSU_EDGES, RSU_RADIUS, classify, load


def breakdown(rows) -> dict:
    """Return per-(edge, lane) halting sample counts, stop events and samples."""
    by_time = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    if not times:
        return {"error": "empty"}

    prev_pos: dict[str, tuple[float, float, float]] = {}
    derived: dict[tuple[float, str], float] = {}
    was_halted: dict[str, bool] = {}

    samples = defaultdict(int)
    halts = defaultdict(int)
    rsu_samples = defaultdict(int)
    rsu_halts = defaultdict(int)
    stop_starts = defaultdict(int)
    duration_samples = 0
    duration_halts = 0

    for t in times:
        for (_t, vid, x, y, sp, lane, edge) in by_time[t]:
            if lane is None:
                edge, lane = classify(x, y)
            key = (edge, lane)
            if sp is None:
                pp = prev_pos.get(vid)
                if pp is not None:
                    px, py, pt = pp
                    d = math.hypot(x - px, y - py)
                    dt = t - pt
                    if 0 < dt <= 0.5 and d < 50:
                        sp = d / dt
            prev_pos[vid] = (x, y, t)
            if sp is None:
                continue
            samples[key] += 1
            duration_samples += 1
            if edge in RSU_EDGES and (x - RSU_CENTER[0]) ** 2 + (y - RSU_CENTER[1]) ** 2 <= RSU_RADIUS ** 2:
                rsu_samples[key] += 1
            halted = sp < 0.1
            if halted:
                halts[key] += 1
                duration_halts += 1
                if edge in RSU_EDGES and (x - RSU_CENTER[0]) ** 2 + (y - RSU_CENTER[1]) ** 2 <= RSU_RADIUS ** 2:
                    rsu_halts[key] += 1
            if halted and not was_halted.get(vid, False):
                stop_starts[key] += 1
            was_halted[vid] = halted

    n_times = len(times)
    return {
        "span_s": (times[0], times[-1]),
        "n_times": n_times,
        "samples": samples,
        "halts": halts,
        "rsu_samples": rsu_samples,
        "rsu_halts": rsu_halts,
        "stop_starts": stop_starts,
        "total_samples": duration_samples,
        "total_halts": duration_halts,
        "total_rsu_samples": sum(rsu_samples.values()),
        "total_rsu_halts": sum(rsu_halts.values()),
        "total_stop_starts": sum(stop_starts.values()),
    }


def report(label: str, st: dict) -> None:
    print(f"=== {label} ===")
    print(f"  span {st['span_s'][0]}..{st['span_s'][1]}  times={st['n_times']}")
    print(f"  overall halting {st['total_halts'] / max(st['total_samples'], 1):.4f}"
          f"  rsu halting {st['total_rsu_halts'] / max(st['total_rsu_samples'], 1):.4f}"
          f"  stop starts {st['total_stop_starts']}")
    print(f"  {'edge-lane':10s} {'samples':>9s} {'halt':>7s} {'halt%':>7s} "
          f"{'rsu_smp':>9s} {'rsu_halt':>9s} {'rsu%':>7s} {'starts':>7s}")
    keys = sorted(set(st["samples"]) | set(st["halts"]))
    for key in keys:
        s = st["samples"].get(key, 0)
        h = st["halts"].get(key, 0)
        rs = st["rsu_samples"].get(key, 0)
        rh = st["rsu_halts"].get(key, 0)
        ss = st["stop_starts"].get(key, 0)
        print(f"  {str(key[0]) + '-' + str(key[1]):10s} {s:9d} {h:7d} "
              f"{100.0 * h / max(s, 1):6.2f}% {rs:9d} {rh:9d} "
              f"{100.0 * rh / max(rs, 1):6.2f}% {ss:7d}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    args = ap.parse_args(argv)
    st = breakdown(load(args.csv))
    if "error" in st:
        print(f"{args.label}: {st['error']}")
        return 1
    report(args.label, st)
    return 0


if __name__ == "__main__":
    sys.exit(main())
