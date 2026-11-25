#!/usr/bin/env python
"""Stop-event dwell time and location, for both producers.

For every (vehicle, contiguous halted run) we record how long the vehicle stayed
halted (speed < 0.1 m/s) and where it did so.  This separates "how many stops"
from "how long each stop lasts" -- the two independent halves of the halting
fraction.

Usage:
    python tools/stop_dwell.py runs/orig_sock_highM/traj.csv --label ORIG
    python tools/stop_dwell.py runs/lc/base.csv --label BASE
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

from flow_compare import classify, load


def analyse(rows) -> dict:
    by_time = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    prev_pos: dict[str, tuple[float, float, float]] = {}
    open_stop: dict[str, dict] = {}
    durations: list[float] = []
    pos_of_stop: list[float] = []
    edge_of_stop: dict[tuple[int, int], int] = defaultdict(int)
    for t in times:
        for (_t, vid, x, y, sp, lane, edge) in by_time[t]:
            if lane is None:
                edge, lane = classify(x, y)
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
            halted = sp < 0.1
            st = open_stop.get(vid)
            if halted and st is None:
                open_stop[vid] = {"t0": t, "x": x, "edge": edge, "lane": lane}
            elif not halted and st is not None:
                durations.append(t - st["t0"])
                pos_of_stop.append(st["x"])
                edge_of_stop[(st["edge"], st["lane"])] += 1
                del open_stop[vid]
    for vid, st in open_stop.items():
        durations.append(times[-1] - st["t0"])
        pos_of_stop.append(st["x"])
        edge_of_stop[(st["edge"], st["lane"])] += 1
    durations.sort()
    n = len(durations)
    q = lambda p: durations[min(n - 1, int(n * p))] if n else 0.0
    return {
        "n": n,
        "mean": sum(durations) / n if n else 0.0,
        "p50": q(0.5),
        "p75": q(0.75),
        "p90": q(0.9),
        "p99": q(0.99),
        "ge_1s": sum(1 for d in durations if d >= 1.0) / n if n else 0.0,
        "ge_2s": sum(1 for d in durations if d >= 2.0) / n if n else 0.0,
        "edge_of_stop": dict(edge_of_stop),
        "mean_pos": sum(pos_of_stop) / n if n else 0.0,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    args = ap.parse_args(argv)
    st = analyse(load(args.csv))
    print(f"=== {args.label} ===")
    print(f"  stop events        {st['n']}")
    print(f"  dwell mean/p50/p75/p90/p99  {st['mean']:.2f} / {st['p50']:.2f} / "
          f"{st['p75']:.2f} / {st['p90']:.2f} / {st['p99']:.2f} s")
    print(f"  share dwell >=1s / >=2s   {100 * st['ge_1s']:.1f}% / {100 * st['ge_2s']:.1f}%")
    print(f"  stop-start location (edge-lane: count) {dict(sorted(st['edge_of_stop'].items()))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
