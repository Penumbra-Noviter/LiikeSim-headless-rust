#!/usr/bin/env python
"""验收误差评分：按「验收带半宽归一化的越界距离之和」给配置排序。

规则（第 5 轮确立的口径）：对每个有目标带的指标，
  - 落在带内 → 贡献 0
  - 越界 → 贡献 = 越界距离 / 半宽
对单边带（`>= lo`）没有半宽，退化为「越界距离 / 该指标带宽」的固定尺度：
`ramp_speed_ms` 用 0.5（与 merge 同一速度尺度）、`inject_edge1` 用 0.05。

用法：
    python tools/accept_error.py runs/r7/base.csv runs/r7/gain.csv
    python tools/accept_error.py --rewards 2>&1=--2.677 --rewards 3=--2.4 <csv>...
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from r5_accept import TARGETS, metrics

# 单边带的归一化尺度（无量纲化用）
ONE_SIDED_SCALE = {"ramp_speed_ms": 0.5, "inject_edge1": 0.05}
# 双边带的半宽（由 TARGETS 推出）
def _half_width(lo, hi, name: str) -> float:
    if lo is not None and hi is not None:
        return (hi - lo) / 2.0
    return ONE_SIDED_SCALE.get(name, 1.0)


def score(st: dict, reward: float | None = None) -> tuple[float, list[tuple[str, float]]]:
    """返回 (总误差, [(指标, 贡献), ...])。"""
    rows: list[tuple[str, float]] = []
    for name, (lo, hi, _unit) in TARGETS.items():
        v = st.get(name)
        if v is None:
            continue
        hw = _half_width(lo, hi, name)
        out = 0.0
        if lo is not None and v < lo:
            out = lo - v
        elif hi is not None and v > hi:
            out = v - hi
        rows.append((name, out / hw))
    if reward is not None:
        rows.append(("mean_reward", max(0.0, -2.5 - reward) / 0.5 if reward < -2.5
                     else (max(0.0, reward - (-1.5)) / 0.5)))
    return sum(c for _n, c in rows), rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csvs", nargs="+", help="path 或 path:label")
    ap.add_argument("--rewards", nargs="*", default=[],
                    help="端到端平均奖励，形如 label=value（label 需与 csv 标签一致）")
    args = ap.parse_args(argv)

    rewards: dict[str, float] = {}
    for item in args.rewards:
        lab, val = item.rsplit("=", 1)
        rewards[lab] = float(val)

    cols: list[tuple[str, dict]] = []
    for item in args.csvs:
        if ":" in item and not Path(item).exists():
            raw, label = item.rsplit(":", 1)
        else:
            raw, label = item, Path(item).stem
        cols.append((label, metrics(Path(raw))))

    print(f"{'metric':22s}{'target':>16s}" + "".join(f"{lab:>13s}" for lab, _ in cols))
    print("-" * (38 + 13 * len(cols)))
    for name, (lo, hi, unit) in TARGETS.items():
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
                cells.append(f"{'-':>13s}")
                continue
            ok = (lo is None or v >= lo) and (hi is None or v <= hi)
            cells.append(f"{f'{v:g}{'✓' if ok else '✗'}':>13s}")
        print(f"{name:22s}{tgt:>16s}" + "".join(cells))

    print()
    print(f"{'归一化误差总和':22s}{'（越小越好）':>16s}", end="")
    totals = []
    for lab, st in cols:
        tot, _rows = score(st, rewards.get(lab))
        totals.append((lab, tot, _rows))
        print(f"{tot:13.2f}", end="")
    print("\n")
    for lab, tot, rows in totals:
        parts = ", ".join(f"{n}={c:.2f}" for n, c in rows if c > 1e-9)
        print(f"  {lab:14s} 总={tot:6.2f}  越界项：{parts or '（全在带内）'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
