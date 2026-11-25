#!/usr/bin/env python
"""第 5 轮验收对照表：一次把多个轨迹 CSV 的 8 项指标并排打印。

目标（交接文档 §5）：

    rsu_mean_halting      0.10 – 0.13
    stop_events           350 – 500
    ramp_speed_ms         >= 9.0
    merge_speed_ms        11.7 ± 0.5
    mean_vehicle_count    48.7 ± 3
    lane_changes          2178 ± 3%
    inject_edge1          >= 0.619 辆/s（300–3600 s 窗口）
    mean_reward           −2.5 – −1.5（需另跑端到端，本表不覆盖）

用法：
    python tools/r5_accept.py runs/r5/base.csv:默认 runs/r5/g0.csv:g0 ...
"""

from __future__ import annotations

import argparse
import statistics
import sys
from pathlib import Path

from flow_compare import analyse, load, set_force_geometry

INJECT_T0 = 300.0
INJECT_T1 = 3600.0

# 指标 -> (目标下界, 目标上界, 单位)；None 表示不设界
TARGETS = {
    "rsu_mean_halting": (0.10, 0.13, ""),
    "stop_events": (350, 500, ""),
    "ramp_speed_ms": (9.0, None, "m/s"),
    "merge_speed_ms": (11.2, 12.2, "m/s"),
    "mean_vehicle_count": (45.7, 51.7, "veh"),
    "lane_changes": (2112.7, 2243.3, ""),
    "inject_edge1": (0.619, None, "veh/s"),
}

ORDER = list(TARGETS)


def injection(rows, edge: int = 1) -> float:
    """按 300–3600 s 窗口统计输入路段的注入率（辆/s）。"""
    first: dict[str, float] = {}
    for (t, vid, _x, _y, _sp, _lane, e) in rows:
        if e != edge:
            continue
        if vid not in first or t < first[vid]:
            first[vid] = t
    n = sum(1 for t in first.values() if INJECT_T0 <= t <= INJECT_T1)
    return n / (INJECT_T1 - INJECT_T0)


def metrics(path: Path) -> dict:
    rows = load(str(path))
    st = analyse(rows)
    if "error" in st:
        raise SystemExit(f"{path}: {st['error']}")
    st.pop("series", None)
    st["inject_edge1"] = round(injection(rows), 3)
    return st


def verdict(name: str, value: float) -> str:
    lo, hi, _ = TARGETS[name]
    if lo is not None and value < lo:
        return "✗"
    if hi is not None and value > hi:
        return "✗"
    return "✓"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csvs", nargs="+", help="path 或 path:label")
    ap.add_argument("--geometry", action="store_true",
                    help="忽略轨迹 CSV 的 edge/lane 列，两侧统一用几何分类")
    args = ap.parse_args(argv)
    set_force_geometry(args.geometry)

    cols: list[tuple[str, dict]] = []
    for item in args.csvs:
        if ":" in item and not Path(item).exists():
            raw, label = item.rsplit(":", 1)
        else:
            raw, label = item, Path(item).stem
        cols.append((label, metrics(Path(raw))))

    head = f"{'metric':20s} {'target':>16s} " + " ".join(f"{lab:>14s}" for lab, _ in cols)
    print(head)
    print("-" * len(head))
    for name in ORDER:
        lo, hi, unit = TARGETS[name]
        if lo is not None and hi is not None:
            tgt = f"{lo:g}–{hi:g}{unit}"
        elif lo is not None:
            tgt = f">={lo:g}{unit}"
        else:
            tgt = f"<={hi:g}{unit}"
        cells = []
        for _lab, st in cols:
            v = st.get(name)
            if v is None:
                cells.append(f"{'-':>14s}")
            else:
                cells.append(f"{f'{v:g} {verdict(name, v)}':>14s}")
        print(f"{name:20s} {tgt:>16s} " + " ".join(cells))

    # 附加：不在验收表内但用于诊断的几项
    for name in ("unique_vehicles", "peak_vehicle_count", "rsu_mean_speed_ms", "vsl_speed_ms",
                 "trip_time_mean_s"):
        cells = " ".join(f"{st.get(name, '-'):>14}" for _lab, st in cols)
        print(f"{name:20s} {'(诊断)':>16s} {cells}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
