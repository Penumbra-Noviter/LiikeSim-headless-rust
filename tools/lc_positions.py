# -*- coding: utf-8 -*-
"""换道位置分布：把「同一路段内 lane 发生变化」的样本按里程分箱。

用途：判断本实现与原版的换道**时机**是否一致。第 6 轮实测原版 edge3 lane3
（加速车道）均占 3.94 辆、本实现 2.74 —— 若本实现的匝道车更早并回 lane2，
换道位置的分布应当整体更靠前（pos 更小）。

用法：
    python lc_positions.py ..\\runs\\orig_sock_highM\\traj.csv:ORIG ..\\runs\\r6\\base.csv:BASE
    python lc_positions.py --edge 3 --from-lane 3 --to-lane 2 <csv>:<label> [...]

两侧轨迹 CSV 列名不同（本实现 `sim_time,vehicle_id,x,y,speed,lane,edge,pos`；
原版 `sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y`），这里按表头自适应。
"""
from __future__ import annotations

import sys
from collections import defaultdict

__all__ = ["load_transitions", "main"]

_COL_ALIASES = {
    "time": ("sim_time", "time"),
    "vid": ("vehicle_id", "vehicleId", "id"),
    "edge": ("edge", "edge_id"),
    "lane": ("lane", "lane_id"),
    "pos": ("position", "pos", "travel_pos"),
    "speed": ("speed",),
    "tr": ("is_transfer",),
}


def _resolve(header: list[str]) -> dict[str, int]:
    idx: dict[str, int] = {}
    for key, alts in _COL_ALIASES.items():
        for a in alts:
            if a in header:
                idx[key] = header.index(a)
                break
    return idx


def load_transitions(path: str) -> list[tuple[int, int, int, float, float]]:
    """读一条轨迹，返回 `(edge, from_lane, to_lane, pos, speed)` 的换道样本。"""
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        header = f.readline().strip().split(",")
        col = _resolve(header)
        need = ("vid", "edge", "lane", "pos")
        if any(k not in col for k in need):
            raise SystemExit(f"{path}: 缺少列，表头={header}")
        last: dict[str, tuple[int, int, float]] = {}
        out = []
        for line in f:
            parts = line.rstrip("\n").split(",")
            if len(parts) < len(header):
                continue
            vid = parts[col["vid"]]
            try:
                edge = int(float(parts[col["edge"]]))
                lane = int(float(parts[col["lane"]]))
                pos = float(parts[col["pos"]])
            except ValueError:
                continue
            sp = float(parts[col["speed"]]) if "speed" in col else float("nan")
            prev = last.get(vid)
            last[vid] = (edge, lane, pos)
            if prev is None:
                continue
            pe, pl, _ = prev
            # 只统计同一路段内的换道（跨路段/进连接器时 edge 会变）
            if edge == pe and lane != pl:
                out.append((edge, pl, lane, pos, sp))
        return out


def _hist(vals: list[float], lo: float, hi: float, step: float) -> list[tuple[float, float, int]]:
    bins: dict[int, int] = defaultdict(int)
    for v in vals:
        bins[int((v - lo) // step)] += 1
    rows = []
    k = int((hi - lo) // step)
    for i in range(k + 1):
        rows.append((lo + i * step, lo + (i + 1) * step, bins.get(i, 0)))
    return rows


def main(argv: list[str]) -> int:
    edge = 3
    from_lane = 3
    to_lane = 2
    lo, hi, step = 0.0, 160.0, 10.0
    files: list[tuple[str, str]] = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--edge":
            edge = int(argv[i + 1]); i += 2
        elif a == "--from-lane":
            from_lane = int(argv[i + 1]); i += 2
        elif a == "--to-lane":
            to_lane = int(argv[i + 1]); i += 2
        elif a == "--bin":
            step = float(argv[i + 1]); i += 2
        elif a == "--max":
            hi = float(argv[i + 1]); i += 2
        else:
            if ":" in a and not a[1:3] == ":\\":
                p, lab = a.rsplit(":", 1)
            else:
                p, lab = a, a
            files.append((p, lab))
            i += 1

    series: dict[str, list[float]] = {}
    for path, lab in files:
        trs = [t for t in load_transitions(path) if t[0] == edge and t[1] == from_lane and t[2] == to_lane]
        series[lab] = [t[3] for t in trs]
        sp = [t[4] for t in trs]
        if trs:
            sp_sorted = sorted(sp)
            p50 = sp_sorted[len(sp_sorted) // 2]
            print(f"{lab}: n={len(trs)}  pos p10/p50/p90 = "
                  f"{sorted(series[lab])[len(trs)//10]:.1f}/"
                  f"{sorted(series[lab])[len(trs)//2]:.1f}/"
                  f"{sorted(series[lab])[9*len(trs)//10]:.1f} m  "
                  f"speed p50={p50:.2f} m/s")
        else:
            print(f"{lab}: n=0（edge{edge} lane{from_lane}→{to_lane} 无换道样本）")

    rows = {lab: _hist(v, lo, hi, step) for lab, v in series.items()}
    hdr = f"{'pos 区间':>14}" + "".join(f"{lab:>10}" for _, lab in files)
    print()
    print(hdr)
    print("-" * len(hdr))
    for i in range(len(next(iter(rows.values()))) if rows else 0):
        lo_i, hi_i, _ = next(iter(rows.values()))[i]
        line = f"{lo_i:>6.0f}–{hi_i:<7.0f}"
        for _, lab in files:
            line += f"{rows[lab][i][2]:>10d}"
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
