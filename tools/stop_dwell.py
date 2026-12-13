#!/usr/bin/env python
"""Stop-event dwell time and location, for both producers.

For every (vehicle, contiguous halted run) we record how long the vehicle stayed
halted (speed < 0.1 m/s) and where it did so.  This separates "how many stops"
from "how long each stop lasts" -- the two independent halves of the halting
fraction.

**Stop-start zones** (`--zones` section, 2026-12-13 / T-60A): 每个停驶段按起点的
(edge, pos, 连接器归属) 分成 `entry`（edge1/5）/ `travel`（路段）/ `merge_road`
（edge3 最后 30 m）/ `connector`（连接器：本实现 `pos<0`，原版 `is_transfer=1`）。
连接器判据两侧相反，见 `CODE_WIKI.md` §8.3；本段**两侧各自判**，不共用列。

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

# 几何折线长（CODE_WIKI.md §8.5）与合流带长度（ZIP_APPROACH_ZONE，标定项）
ROAD_LEN_3 = 112.340003
MERGE_M = 30.0


def zone_of_stop(edge: int, pos: float | None, on_conn: bool) -> str:
    """停驶段起点的分区（互斥穷尽）。连接器优先，其次入口，再次合流带，其余路段。"""
    if on_conn:
        return "connector"
    if edge in (1, 5):
        return "entry"
    if edge == 3 and pos is not None and pos >= ROAD_LEN_3 - MERGE_M:
        return "merge_road"
    return "travel"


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
    zone_of: dict[str, int] = defaultdict(int)
    zone_dwell: dict[str, list[float]] = defaultdict(list)
    for t in times:
        for row in by_time[t]:
            _t, vid, x, y, sp, lane, edge = row[:7]
            extras = row[7:]
            pos_val: float | None = None
            on_conn = False
            if len(extras) >= 3:
                p_own, p_orig, tr = extras[0], extras[1], extras[2]
                if p_own is not None:
                    pos_val = p_own
                    on_conn = p_own < 0
                elif p_orig is not None:
                    pos_val = p_orig
                    on_conn = tr == 1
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
                open_stop[vid] = {
                    "t0": t, "x": x, "edge": edge, "lane": lane,
                    "zone": zone_of_stop(edge, pos_val, on_conn),
                }
            elif not halted and st is not None:
                d = t - st["t0"]
                durations.append(d)
                pos_of_stop.append(st["x"])
                edge_of_stop[(st["edge"], st["lane"])] += 1
                zone_of[st["zone"]] += 1
                zone_dwell[st["zone"]].append(d)
                del open_stop[vid]
    for vid, st in open_stop.items():
        d = times[-1] - st["t0"]
        durations.append(d)
        pos_of_stop.append(st["x"])
        edge_of_stop[(st["edge"], st["lane"])] += 1
        zone_of[st["zone"]] += 1
        zone_dwell[st["zone"]].append(d)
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
        "zone_of": dict(zone_of),
        "zone_dwell": {z: (len(v), sum(v) / len(v)) for z, v in zone_dwell.items()},
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    args = ap.parse_args(argv)
    st = analyse(load(args.csv, extra_cols=("pos", "position", "is_transfer")))
    print(f"=== {args.label} ===")
    print(f"  stop events        {st['n']}")
    print(f"  dwell mean/p50/p75/p90/p99  {st['mean']:.2f} / {st['p50']:.2f} / "
          f"{st['p75']:.2f} / {st['p90']:.2f} / {st['p99']:.2f} s")
    print(f"  share dwell >=1s / >=2s   {100 * st['ge_1s']:.1f}% / {100 * st['ge_2s']:.1f}%")
    print(f"  stop-start location (edge-lane: count) {dict(sorted(st['edge_of_stop'].items()))}")
    zones = st["zone_of"]
    tot = sum(zones.values())
    print(f"  stop-start zone (count / share / mean dwell)  "
          + "  ".join(f"{z}: {zones[z]} / {100.0 * zones[z] / max(tot, 1):.1f}% / "
                      f"{st['zone_dwell'][z][1]:.2f}s" for z in ("entry", "merge_road", "connector", "travel")
                      if z in zones))
    return 0


if __name__ == "__main__":
    sys.exit(main())
