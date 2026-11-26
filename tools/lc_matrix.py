#!/usr/bin/env python
"""换道矩阵：按 (edge, from_lane → to_lane) 统计换道次数，并给出各车道的样本占比/均速。

用途：回答「两侧的车道分流是不是同一回事」。这是第 7 轮定位「拥堵位置换位」的关键测量
（见 README「第 7 轮」7.4）——本实现的换道真实发生次数与「想换但选不出目标」的车辆步
之比约为 1:64，光看总数看不出问题，必须按方向拆开。

两侧 CSV 通用：本实现 `sim_time,vehicle_id,x,y,speed,lane,edge,pos`；
原版 `sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y`。

用法：
    python tools/lc_matrix.py runs/orig_sock_highM/traj.csv:ORIG runs/r7/ctl.csv:ctl
    python tools/lc_matrix.py --keep-conn runs/r7/ctl.csv:ctl   # 含连接器样本
"""
from __future__ import annotations

import argparse
import sys
from collections import Counter, defaultdict
from pathlib import Path

from lc_positions import load_transitions

__all__ = ["load_lane_share", "lane_change_matrix", "main"]


def load_lane_share(path: str, keep_conn: bool = False) -> tuple[Counter, Counter]:
    """统计各 `(edge, lane)` 的样本数与速度累加。

    Args:
        path: 轨迹 CSV。
        keep_conn: 是否保留连接器样本。原版看 `is_transfer`，本实现看 `pos < 0`；
            **默认两侧都剔除**，否则会出现「原版剔了、本实现没剔」的双口径
            （见 README「第 7 轮」7.5）。

    Returns:
        `(样本数 Counter, 速度累加 Counter)`，键为 `(edge, lane)`。
    """
    cnt: Counter = Counter()
    spd: Counter = Counter()
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        header = f.readline().strip().split(",")
        col = {n: i for i, n in enumerate(header)}
        ei, li = col["edge"], col["lane"]
        si = col.get("speed")
        ti = col.get("is_transfer")
        pc = col.get("pos", col.get("position"))
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < len(header):
                continue
            try:
                e = int(float(p[ei]))
                l = int(float(p[li]))
            except ValueError:
                continue
            if not keep_conn:
                try:
                    pos = float(p[pc]) if pc is not None else 0.0
                except (ValueError, IndexError):
                    pos = 0.0
                in_conn = (int(float(p[ti])) == 1) if ti is not None else (pos < 0)
                if in_conn:
                    continue
            cnt[(e, l)] += 1
            if si is not None:
                spd[(e, l)] += float(p[si])
    return cnt, spd


def lane_change_matrix(path: str) -> Counter:
    """返回 `(edge, from_lane, to_lane) -> 次数`。"""
    mat: Counter = Counter()
    for (e, fl, tl, _pos, _sp) in load_transitions(path):
        mat[(e, fl, tl)] += 1
    return mat


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csvs", nargs="+", help="path 或 path:label")
    ap.add_argument("--keep-conn", action="store_true",
                    help="保留连接器样本（默认为统一口径剔除）")
    args = ap.parse_args(argv)

    specs: list[tuple[str, str]] = []
    for a in args.csvs:
        if ":" in a and not Path(a).exists() and a[1:3] != ":\\":
            raw, lab = a.rsplit(":", 1)
        else:
            raw, lab = a, Path(a).stem
        specs.append((raw, lab))

    for path, lab in specs:
        mat = lane_change_matrix(path)
        cnt, spd = load_lane_share(path, args.keep_conn)
        print(f"===== {lab} =====")
        print("  换道矩阵（edge: from->to = n）:")
        by_edge: dict[int, list[tuple[int, int, int]]] = defaultdict(list)
        for (e, fl, tl), n in mat.items():
            by_edge[e].append((fl, tl, n))
        for e in sorted(by_edge):
            tot = sum(n for _fl, _tl, n in by_edge[e])
            parts = ", ".join(f"{fl}->{tl}:{n}" for fl, tl, n in sorted(by_edge[e]))
            print(f"    edge{e}: 共 {tot:5d}  [{parts}]")
        print(f"  逐车道样本占比（{'含' if args.keep_conn else '剔除'}连接器样本）:")
        for e in sorted({k[0] for k in cnt}):
            lane_keys = sorted(k[1] for k in cnt if k[0] == e)
            esum = sum(cnt[(e, l)] for l in lane_keys)
            if not esum:
                continue
            cells = []
            for l in lane_keys:
                n = cnt[(e, l)]
                msp = spd[(e, l)] / n if n else 0.0
                cells.append(f"lane{l}: {n / esum:5.1%} @{msp:5.2f}")
            print(f"    edge{e} (n={esum}): " + "  ".join(cells))
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
