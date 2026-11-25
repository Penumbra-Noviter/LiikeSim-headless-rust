"""路段内沿里程分带的速度/密度剖面，用于定位「在哪里丢速度」。

按 (edge, 里程带) 聚合样本，输出平均速度、样本数、低速占比。两侧 traj 通用。

用法：
    python speed_profile.py runs/orig_sock_highM/traj.csv --label ORIG --edges 1,2,3,4 --band 30
    python speed_profile.py runs/base/rs_cur.csv --label RUST --edges 1,2,3,4 --band 30
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edges", default="1,2,3,4")
    ap.add_argument("--band", type=float, default=30.0)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    ap.add_argument("--slow", type=float, default=2.0, help="计为「低速」的速度阈值 m/s")
    args = ap.parse_args()

    edges = {int(x) for x in args.edges.split(",")}
    acc: dict[tuple[int, int], list[float]] = defaultdict(list)   # (edge, band) -> speeds
    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {n: header.index(n) for n in header}
        pos_col = idx.get("position", idx.get("pos"))
        has_tr = "is_transfer" in idx
        for row in reader:
            if not row:
                continue
            try:
                edge = int(float(row[idx["edge"]]))
                if edge not in edges:
                    continue
                t = float(row[idx["sim_time"]])
                if not (args.t0 <= t <= args.t1):
                    continue
                pos = float(row[pos_col])
                speed = float(row[idx["speed"]])
            except (ValueError, IndexError):
                continue
            if has_tr and int(float(row[idx["is_transfer"]])) == 1:
                continue    # 连接器里程，不属于路段里程剖面
            if pos < 0:
                continue
            acc[(edge, int(pos // args.band))].append(speed)

    print(f"# {args.label} 分带速度剖面（band={args.band:g} m，{args.t0:g}-{args.t1:g}s，已剔除 transfer 样本）")
    for edge in sorted(edges):
        keys = sorted(k for k in acc if k[0] == edge)
        if not keys:
            continue
        print(f"\n  edge {edge}:")
        print(f"    {'里程带':>12}{'样本':>9}{'均速':>8}{'p10':>7}{'低速占比':>10}")
        for k in keys:
            vals = sorted(acc[k])
            n = len(vals)
            if n < 20:
                continue
            lo = k[1] * args.band
            slow = sum(1 for v in vals if v < args.slow) / n
            print(f"    {lo:5.0f}-{lo + args.band:5.0f}m{n:9d}{sum(vals) / n:8.2f}"
                  f"{vals[int(.1 * n)]:7.2f}{slow:10.1%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
