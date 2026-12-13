#!/usr/bin/env python
"""Compare traffic-flow statistics between the original jar and liikesim-rs trajectories.

Input CSV columns (both producers): sim_time, vehicle_id, x, y [, speed, lane, edge]

The original has no lane/edge columns, so both are inferred from geometry using the
`ramp_merge_2_zadao*` layout (shared by every variant of this network -- only volumes
differ):

    road 1 : 2 lanes, x 2612..2821, y ~1981.3
    road 5 : ramp, 1 lane, x 2666..2803, y ~2025 (rises above y=2003)
    road 2 : 3 lanes, x 2841..2954, y ~1982.5
    road 3 : 3 lanes, x 2968..3080, y ~1982.4
    road 4 : 2 lanes, x 3110..3410, y ~1980.6

Usage
-----
    python tools/flow_compare.py traj.csv [--label orig] [--json out.json]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict

RSU_CENTER = (2996.33, 1982.88)
RSU_RADIUS = 200.0

# 与训练程序 run config 的 region_lane_filters 一致：
#   vsl   = 圆内 edges 1,2 的 lanes 1,2
#   merge = 整条 edge 3（不限圆）
#   ramp  = 圆内 edge 5 + edge 2 的 lane 3
REGION_FILTERS = {
    "vsl": {1: (1, 2), 2: (1, 2)},
    "merge": {3: None},
    "ramp": {5: None, 2: (3,)},
}
REGION_RSU = {"vsl": True, "merge": False, "ramp": True}

# edge -> (x_lo, x_hi, lane_centers, y_floor)
EDGES = {
    1: (2600.0, 2835.0, [1979.55, 1983.05], None),
    2: (2835.0, 2961.0, [1979.07, 1982.57, 1986.07], None),
    3: (2961.0, 3086.0, [1978.90, 1982.40, 1985.90], None),
    4: (3086.0, 3500.0, [1979.08, 1982.58], None),
    5: (2600.0, 2835.0, [2025.0], 2003.0),  # ramp: same x band as road 1, y > 2003
}

# reward-region lanes used by the training program (mainline_lanes default)
RSU_EDGES = (2, 3)

# `--geometry` 开关：忽略 CSV 自带的 edge/lane 列，一律用几何分类。
# 原版 socket 轨迹没有 edge/lane 列，本来就只能走几何分类；本实现带列且把连接器上的车
# 标成 `edge=<下游路段>`，于是「连接器里的排队」整块不计入 RSU 圈（edges 2–3）。
# 做双侧对拍时必须用同一口径，否则 rsu_mean_halting 不可比（见交付文档 §8.2）。
FORCE_GEOMETRY = False


def set_force_geometry(on: bool) -> None:
    """开关强制几何分类（两侧同口径对拍用）。"""
    global FORCE_GEOMETRY
    FORCE_GEOMETRY = on


def classify(x: float, y: float) -> tuple[int, int]:
    """Infer (edge, lane) from a cartesian position."""
    if y > 2003.0:
        return 5, 1
    for edge, (lo, hi, centers, _floor) in EDGES.items():
        if edge == 5:
            continue
        if lo <= x < hi:
            best, best_d = 1, float("inf")
            for i, c in enumerate(centers, start=1):
                d = abs(y - c)
                if d < best_d:
                    best, best_d = i, d
            return edge, best
    return 0, 0


def load(path: str, extra_cols: tuple[str, ...] = ()):
    """Yield parsed rows as tuples; auto-detects the optional columns.

    `extra_cols` 里的列按给定顺序**追加到行尾**（该 CSV 没有这一列时填 `None`），
    让需要 `pos` / `position` / `is_transfer` 等列的只读工具复用**同一个加载口**
    （不重推第三份 CSV 解析器）。不传时行元组仍是原来的 7 项 ⇒ 既有调用方零影响。
    """
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        header = fh.readline().strip().split(",")
        cols = {name: i for i, name in enumerate(header)}
        has_speed = "speed" in cols
        has_lane = "lane" in cols and "edge" in cols
        extra_idx = [cols.get(name) for name in extra_cols]
        rows = []
        for line in fh:
            if not line.strip():
                continue
            parts = line.rstrip("\n").split(",")
            try:
                t = float(parts[cols["sim_time"]])
                vid = parts[cols["vehicle_id"]]
                x = float(parts[cols["x"]])
                y = float(parts[cols["y"]])
            except (ValueError, IndexError):
                continue
            if has_speed:
                try:
                    sp = float(parts[cols["speed"]])
                except (ValueError, IndexError):
                    sp = None
                lane = int(parts[cols["lane"]]) if has_lane else None
                edge = int(parts[cols["edge"]]) if has_lane else None
            else:
                sp, lane, edge = None, None, None
            if extra_idx:
                extras = []
                for i in extra_idx:
                    if i is None:
                        extras.append(None)
                        continue
                    try:
                        extras.append(float(parts[i]))
                    except (ValueError, IndexError):
                        extras.append(None)
                rows.append((t, vid, x, y, sp, lane, edge, *extras))
                continue
            rows.append((t, vid, x, y, sp, lane, edge))
    return rows


def analyse(rows) -> dict:
    """Aggregate one trajectory dump into the metrics we compare."""
    by_time = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    if not times:
        return {"error": "empty"}

    # ---- per-vehicle bookkeeping -------------------------------------------
    first_seen: dict[str, float] = {}
    last_seen: dict[str, float] = {}
    prev_pos: dict[str, tuple[float, float, float]] = {}
    lane_changes = 0
    prev_lane: dict[str, int] = {}
    travel = defaultdict(float)  # vehicle -> driven distance
    stop_events = 0
    was_halted: dict[str, bool] = {}

    # ---- per-second series -------------------------------------------------
    series = []  # (t, total, circle_count, circle_speed_sum, circle_halt, rsu_veh_samples)
    edge_lane_hist = defaultdict(int)
    derived_speed: dict[tuple[float, str], float] = {}
    for t in times:
        group = by_time[t]
        circle = []
        for (_t, vid, x, y, sp, lane, edge) in group:
            if vid not in first_seen:
                first_seen[vid] = t
            last_seen[vid] = t
            if lane is None or FORCE_GEOMETRY:
                edge, lane = classify(x, y)
            edge_lane_hist[(edge, lane)] += 1
            if vid in prev_pos:
                px, py, pt = prev_pos[vid]
                d = math.hypot(x - px, y - py)
                dt = t - pt
                if 0 < dt <= 0.5 and d < 50:  # ignore lane-jump / edge-jump artefacts
                    travel[vid] += d
                    if sp is None:
                        sp = d / dt
            prev_pos[vid] = (x, y, t)
            if sp is not None:
                derived_speed[(t, vid)] = sp
                halted = sp < 0.1
                if halted and not was_halted.get(vid, False):
                    stop_events += 1
                was_halted[vid] = halted
            pl = prev_lane.get(vid)
            if pl is not None and pl != lane:
                lane_changes += 1
            prev_lane[vid] = lane
            d2 = (x - RSU_CENTER[0]) ** 2 + (y - RSU_CENTER[1]) ** 2
            if d2 <= RSU_RADIUS * RSU_RADIUS and edge in RSU_EDGES:
                if sp is not None:
                    circle.append(sp)
        n = len(group)
        series.append((
            t, n, len(circle),
            sum(circle) if circle else 0.0,
            sum(1 for s in circle if s < 0.1),
        ))

    # ---- 按训练程序的奖励分区（vsl / merge / ramp）统计，口径见 REGION_FILTERS ----
    region = {name: [0, 0.0, 0] for name in REGION_FILTERS}  # 样本数, 速度和, 停车样本
    for t in times:
        for (_t, _vid, x, y, _sp, lane, edge) in by_time[t]:
            sp = derived_speed.get((t, _vid))
            if sp is None:
                continue
            if lane is None or FORCE_GEOMETRY:
                edge, lane = classify(x, y)
            for name, filters in REGION_FILTERS.items():
                if edge not in filters:
                    continue
                allow = filters[edge]
                if allow is not None and lane not in allow:
                    continue
                if REGION_RSU[name]:
                    d2 = (x - RSU_CENTER[0]) ** 2 + (y - RSU_CENTER[1]) ** 2
                    if d2 > RSU_RADIUS * RSU_RADIUS:
                        continue
                region[name][0] += 1
                region[name][1] += sp
                if sp < 0.1:
                    region[name][2] += 1
    n_times = len(times)

    total_samples = sum(s[1] for s in series)
    circle_samples = sum(s[2] for s in series)
    circle_speed_sum = sum(s[3] for s in series)
    circle_halt = sum(s[4] for s in series)
    duration = times[-1] - times[0] if len(times) > 1 else 0.0
    trips = [last_seen[v] - first_seen[v] for v in first_seen]

    # new vehicles per 60 s (arrival rhythm)
    arrivals = defaultdict(int)
    for v, t0 in first_seen.items():
        arrivals[int(t0 // 60) * 60] += 1

    return {
        "span_s": [times[0], times[-1]],
        "unique_vehicles": len(first_seen),
        "mean_vehicle_count": round(total_samples / len(series), 3),
        "peak_vehicle_count": max(s[1] for s in series),
        "rsu_mean_speed_ms": round(circle_speed_sum / circle_samples, 3) if circle_samples else None,
        "rsu_mean_vehicle_count": round(circle_samples / len(series), 3),
        "rsu_mean_halting": round(circle_halt / len(series), 3),
        "rsu_sample_count": circle_samples,
        # 训练程序口径（对应 episodes.csv 的 vsl_/merge_/ramp_ 字段）
        "vsl_speed_ms": round(region["vsl"][1] / region["vsl"][0], 3) if region["vsl"][0] else None,
        "vsl_mean_vehicle_count": round(region["vsl"][0] / n_times, 3),
        "merge_speed_ms": round(region["merge"][1] / region["merge"][0], 3) if region["merge"][0] else None,
        "merge_mean_vehicle_count": round(region["merge"][0] / n_times, 3),
        "ramp_speed_ms": round(region["ramp"][1] / region["ramp"][0], 3) if region["ramp"][0] else None,
        "ramp_mean_vehicle_count": round(region["ramp"][0] / n_times, 3),
        "stop_events": stop_events,
        "lane_changes": lane_changes,
        "trip_time_mean_s": round(sum(trips) / len(trips), 2) if trips else None,
        "trip_time_p50_s": round(sorted(trips)[len(trips) // 2], 2) if trips else None,
        "trip_time_p90_s": round(sorted(trips)[int(len(trips) * 0.9)], 2) if trips else None,
        "mean_travel_distance_m": round(sum(travel.values()) / max(len(travel), 1), 1),
        "arrivals_per_60s": {str(k): v for k, v in sorted(arrivals.items())},
        "edge_lane_samples": {f"{e}-{l}": n for (e, l), n in sorted(edge_lane_hist.items()) if e},
        "series": series,
    }


def analyse_dual(rows) -> dict[str, dict]:
    """同一批行按**两套口径**各算一遍：`col` = 信 CSV 的 `edge/lane` 列，`geo` = 按坐标几何分类。

    # 为什么必须两套（TD-140，2026-12-14 批次 66 实测）

    两侧对**连接器样本**的 edge 归属相反：原版 `is_transfer=1` 保留**上游** `from_edge`（3），
    本实现记**下游**（4）。而 `RSU_EDGES = (2, 3)`、各区域也按 edge 过滤 ⇒ **任何「按 edge 过滤」
    的指标在单一口径下都只是在量不同的东西**：同一份本实现轨迹，连接器内停驶在列口径下**整块
    不计入 RSU 圈**（实测 `rsu_mean_halting` 0.005 vs 几何口径 0.058，**11×**）。

    口径无关的量（`unique_vehicles` / `mean_vehicle_count` / `peak_vehicle_count` / `stop_events`）
    两套**必然相同**，调用方可据此自检（见 `.scratch/batch67-t67a/falsify.py` 的断言）。
    `lane_changes` 则**依赖**口径（几何分类会把 lane 归属改写：实测 2178 → 3109）⇒ 换道类指标
    仍以列口径为准，不可随 halting 一起切。
    """
    prev = FORCE_GEOMETRY
    try:
        set_force_geometry(False)
        col = analyse(rows)
        set_force_geometry(True)
        geo = analyse(rows)
    finally:
        set_force_geometry(prev)
    return {"col": col, "geo": geo}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    ap.add_argument("--json", default="")
    ap.add_argument("--series-csv", default="")
    ap.add_argument("--geometry", action="store_true",
                    help="忽略 CSV 的 edge/lane 列，一律用几何分类（与原版同一口径）")
    args = ap.parse_args(argv)

    set_force_geometry(args.geometry)

    stats = analyse(load(args.csv))
    if "error" in stats:
        print(f"{args.label}: {stats['error']}")
        return 1
    series = stats.pop("series")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(stats, fh, ensure_ascii=False, indent=2)
    if args.series_csv:
        with open(args.series_csv, "w", encoding="utf-8") as fh:
            fh.write("sim_time,vehicle_count,rsu_vehicle_count,rsu_speed_sum,rsu_halting\n")
            for row in series:
                fh.write(",".join(str(x) for x in row) + "\n")
    print(f"=== {args.label} ===")
    for k, v in stats.items():
        if k in ("edge_lane_samples", "arrivals_per_60s"):
            continue
        print(f"  {k:26s} {v}")
    print(f"  edge_lane_samples: {stats['edge_lane_samples']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
