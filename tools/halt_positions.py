#!/usr/bin/env python
"""Where do halted samples sit along the road?  (x-position histogram)

Answers "is the parking at the merge point / at the acceleration-lane deadline /
spread over the whole lane?" -- the distinguishing signal between merge-zipper
halting and courtesy-halting.

Usage:
    python tools/halt_positions.py runs/orig_sock_highM/traj.csv --label ORIG
    python tools/halt_positions.py runs/lc/base.csv --label BASE
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

from flow_compare import RSU_CENTER, RSU_EDGES, RSU_RADIUS, classify, load

BIN = 10.0
EDGE_X0 = {1: 2612.0, 2: 2841.7, 3: 2968.2, 4: 3110.6, 5: 2666.7}


def analyse(rows) -> dict:
    by_time = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    prev_pos: dict[str, tuple[float, float, float]] = {}
    # (edge, lane) -> bin index -> [halted, total]
    hist: dict[tuple[int, int], dict[int, list[int]]] = defaultdict(lambda: defaultdict(lambda: [0, 0]))
    for t in times:
        for (_t, vid, x, y, sp, lane, edge) in by_time[t]:
            if lane is None:
                edge, lane = classify(x, y)
            if edge not in EDGE_X0:
                prev_pos[vid] = (x, y, t)
                continue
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
            local = x - EDGE_X0[edge]
            b = int(local // BIN)
            cell = hist[(edge, lane)][b]
            cell[1] += 1
            if sp < 0.1:
                cell[0] += 1
    return hist


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    ap.add_argument("--min-halt", type=int, default=20)
    args = ap.parse_args(argv)
    hist = analyse(load(args.csv))
    print(f"=== {args.label} : halted samples per 10 m bin (only bins with halts) ===")
    for key in sorted(hist):
        bins = hist[key]
        total_h = sum(c[0] for c in bins.values())
        if total_h < args.min_halt:
            continue
        print(f"-- edge {key[0]} lane {key[1]}: halted {total_h}")
        for b in sorted(bins):
            h, n = bins[b]
            if h:
                print(f"     {b * BIN:5.0f}-{b * BIN + BIN:3.0f} m  halt {h:5d} / {n:6d}  = {100.0 * h / max(n, 1):5.2f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
