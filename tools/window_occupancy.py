#!/usr/bin/env python
"""Occupancy and speed inside an x-window (e.g. the 3->4 connector band).

Used to compare "is the merge queue deep?" between the original capture and a
liikesim-rs dump: a saturated merge stores many vehicles in the connector band at
low speed, an unsaturated one stores few.

Usage:
    python tools/window_occupancy.py runs/orig_sock_highM/traj.csv --label ORIG --x 3081 3110
    python tools/window_occupancy.py runs/lc/zipconn.csv --label ZIP --x 3081 3110
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

from flow_compare import load


def analyse(rows, x_lo: float, x_hi: float) -> dict:
    by_time = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    prev_pos: dict[str, tuple[float, float, float]] = {}
    counts: list[int] = []
    speeds: list[float] = []
    slow = 0
    for t in times:
        n = 0
        for (_t, vid, x, y, sp, lane, edge) in by_time[t]:
            pp = prev_pos.get(vid)
            if sp is None and pp is not None:
                px, py, pt = pp
                d = math.hypot(x - px, y - py)
                dt = t - pt
                if 0 < dt <= 0.5 and d < 50:
                    sp = d / dt
            prev_pos[vid] = (x, y, t)
            if x_lo <= x <= x_hi:
                n += 1
                if sp is not None:
                    speeds.append(sp)
                    if sp < 3.0:
                        slow += 1
        counts.append(n)
    n_t = len(counts) or 1
    speeds.sort()
    n_s = len(speeds) or 1
    return {
        "mean_count": sum(counts) / n_t,
        "max_count": max(counts) if counts else 0,
        "share_seconds_nonempty": sum(1 for c in counts if c > 0) / n_t,
        "speed_mean": sum(speeds) / n_s,
        "speed_p10": speeds[int(n_s * 0.10)],
        "speed_p50": speeds[int(n_s * 0.50)],
        "share_speed_below_3": slow / n_s,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    ap.add_argument("--x", nargs=2, type=float, required=True, metavar=("LO", "HI"))
    args = ap.parse_args(argv)
    st = analyse(load(args.csv), args.x[0], args.x[1])
    print(f"=== {args.label}  x in [{args.x[0]}, {args.x[1]}] ===")
    for k, v in st.items():
        print(f"  {k:24s} {v:.4f}" if isinstance(v, float) else f"  {k:24s} {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
