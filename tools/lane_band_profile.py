#!/usr/bin/env python
"""按 (edge, lane, 里程带) 的速度/占用剖面 —— 「哪条车道在哪一段被压慢」的直接测量。

与 `speed_profile.py` 的区别：那个只看 edge 聚合（会把 lane2 的慢和 lane3 的快平均掉），
本工具保留车道维度，用来回答「排队压在哪条车道的哪一段」这类问题（见 README 第 6 轮 6.3）。

两侧 CSV 通用：有 `edge`/`lane` 列就直接用，没有就用 `flow_compare.classify` 几何分类
（原版 socket 轨迹带列，本实现轨迹也带列；`--geometry` 强制几何口径）。

用法：
    python tools/lane_band_profile.py runs/orig_sock_highM/traj.csv --label ORIG --edges 3 --band 20
    python tools/lane_band_profile.py runs/r5/base.csv --label BASE --edges 3 --band 20
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

from flow_compare import classify


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edges", default="2,3")
    ap.add_argument("--band", type=float, default=20.0)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    ap.add_argument("--slow", type=float, default=2.0, help="计为「低速」的速度阈值 m/s")
    ap.add_argument("--min-n", type=int, default=20, help="样本数下限，不足则不打印")
    ap.add_argument("--geometry", action="store_true",
                    help="忽略 edge/lane 列，一律用几何分类（两侧同口径）")
    ap.add_argument("--keep-conn", action="store_true",
                    help="保留连接器样本（默认剔除；两侧口径见下）")
    args = ap.parse_args()

    # **连接器样本的口径（重要）**：原版把连接器上的车标成 `is_transfer=1`（position 为
    # 连接器相对里程），本实现则记成 `pos < 0`。只按 `is_transfer` 过滤会造成
    # 「原版剔了、本实现没剔」的隐式双口径，把本实现的车道占用人为抬高。
    # 因此默认两侧都剔除：ORIG 看 is_transfer，Rust 看 pos < 0。
    edges = {int(x) for x in args.edges.split(",")}
    acc: dict[tuple[int, int, int], list[float]] = defaultdict(list)
    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {n: header.index(n) for n in header}
        pos_col = idx.get("position", idx.get("pos"))
        has_cols = "edge" in idx and "lane" in idx and not args.geometry
        has_tr = "is_transfer" in idx
        for row in reader:
            if not row:
                continue
            try:
                t = float(row[idx["sim_time"]])
                if not (args.t0 <= t <= args.t1):
                    continue
                speed = float(row[idx["speed"]])
                pos = float(row[pos_col])
            except (ValueError, IndexError):
                continue
            if has_cols:
                try:
                    edge = int(float(row[idx["edge"]]))
                    lane = int(float(row[idx["lane"]]))
                except (ValueError, IndexError):
                    continue
            else:
                try:
                    edge, lane = classify(float(row[idx["x"]]), float(row[idx["y"]]))
                except (ValueError, IndexError):
                    continue
            if edge not in edges:
                continue
            if not args.keep_conn:
                is_conn = (int(float(row[idx["is_transfer"]])) == 1) if has_tr else (pos < 0)
                if is_conn:
                    continue    # 连接器里程，不属于路段里程剖面
            if pos < 0:
                continue
            acc[(edge, lane, int(pos // args.band))].append(speed)

    print(f"# {args.label} 分车道分带剖面（band={args.band:g} m，{args.t0:g}-{args.t1:g}s，"
          f"口径={'几何' if args.geometry else 'CSV 列'}）")
    for edge in sorted(edges):
        lanes = sorted({k[1] for k in acc if k[0] == edge})
        if not lanes:
            continue
        print(f"\n  edge {edge}:")
        bands = sorted({k[2] for k in acc if k[0] == edge})
        head = f"    {'里程带':>12}" + "".join(f"{f'lane{l}':>19}" for l in lanes)
        print(head)
        print(f"    {'':>12}" + "".join(f"{'均速/占用/低速':>19}" for _ in lanes))
        for b in bands:
            cells = []
            for lane in lanes:
                vals = sorted(acc.get((edge, lane, b), []))
                n = len(vals)
                if n < args.min_n:
                    cells.append(f"{'-':>19}")
                    continue
                slow = sum(1 for v in vals if v < args.slow) / n
                # 占用 = 每步样本数 / 步数；步数用 band 内最大样本数近似不可靠，
                # 这里直接给「样本数/1000」以便跨带比较，另给均速与低速占比。
                cells.append(f"{sum(vals) / n:7.2f}/{n / 1000:5.1f}/{slow:5.1%}")
            lo = b * args.band
            print(f"    {lo:5.0f}-{lo + args.band:5.0f}m" + "".join(cells))
    return 0


if __name__ == "__main__":
    sys.exit(main())
