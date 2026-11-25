"""投放时刻的「前车距离 → 初速」对应关系，两侧对拍。

用来区分两种可能：
* **公式不同**：同样的前车距离，两侧给出的初速不一样；
* **状态不同**：公式一致，但两侧投放时的前车距离分布不同。

做法：取每辆车首次出现的样本（≈投放后 0.1 s），在同一 (edge, lane) 的同一采样点里
找位置最小的前车，算中心距；把 (中心距, 该车速度) 配对分箱统计。

用法：
    python init_speed_map.py runs/orig_sock_highM/traj.csv --label ORIG --edge 1
    python init_speed_map.py runs/base/rs_cur.csv --label RUST --edge 1
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

BINS = [(15, 17), (17, 19), (19, 21), (21, 24), (24, 28), (28, 35), (35, 60), (60, 1e9)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edge", type=int, default=1)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    args = ap.parse_args()

    # 采样点 -> (edge, lane) -> [(pos, vid, speed)]
    by_sample: dict[float, dict[tuple[int, int], list[tuple[float, str, float]]]] = \
        defaultdict(lambda: defaultdict(list))
    first: dict[str, float] = {}
    birth: dict[str, tuple[int, int, float]] = {}
    has_tr = False

    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {n: header.index(n) for n in header}
        has_tr = "is_transfer" in idx
        pos_col = idx.get("position", idx.get("pos"))
        for row in reader:
            if not row:
                continue
            try:
                edge = int(float(row[idx["edge"]]))
                lane = int(float(row[idx["lane"]]))
                t = round(float(row[idx["sim_time"]]), 4)
                pos = float(row[pos_col])
                speed = float(row[idx["speed"]])
            except (ValueError, IndexError):
                continue
            tr = int(float(row[idx["is_transfer"]])) if has_tr else 0
            vid = row[idx["vehicle_id"]]
            if vid not in first:
                first[vid] = t
                birth[vid] = (edge, lane, speed)
            if tr == 1:
                continue    # 连接器里程，不参与路段前车计算
            by_sample[t][(edge, lane)].append((pos, vid, speed))

    pairs: list[tuple[float, float]] = []
    triples: list[tuple[tuple[float, float], float]] = []   # ((gap, pred_speed), init_speed)
    orphans = 0
    for vid, t in first.items():
        if not (args.t0 <= t <= args.t1):
            continue
        edge = birth[vid][0]
        if edge != args.edge:
            continue
        lane = birth[vid][1]
        cars = [c for c in by_sample[t].get((edge, lane), []) if c[1] != vid]
        ahead = [c for c in cars if c[0] > 0.5]
        if not ahead:
            orphans += 1
            continue
        pred = min(ahead)
        pred_pos, pred_speed = pred[0], pred[2]
        pairs.append((pred_pos, birth[vid][2]))
        triples.append(((pred_pos, pred_speed), birth[vid][2]))

    print(f"# {args.label}: edge {args.edge} 投放样本 {len(pairs) + orphans}（无前车 {orphans}）")
    print(f"  {'前车中心距':>12}{'样本':>8}{'初速均值':>10}{'初速p50':>9}")
    for lo, hi in BINS:
        vals = [s for g, s in pairs if lo <= g < hi]
        if len(vals) < 15:
            continue
        hi_txt = f"{hi:.0f}" if hi < 1e8 else "∞"
        print(f"  {lo:5.0f}-{hi_txt:>5} m{len(vals):8d}{statistics.mean(vals):10.2f}"
              f"{statistics.median(vals):9.2f}")
    if pairs:
        gaps = sorted(g for g, _ in pairs)
        sp = sorted(s for _, s in pairs)
        n = len(gaps)
        print(f"\n  前车距分位: p10={gaps[int(.1 * n)]:.1f} p50={gaps[n // 2]:.1f} p90={gaps[int(.9 * n)]:.1f}")
        print(f"  初速分位  : p10={sp[int(.1 * n)]:.1f} p50={sp[n // 2]:.1f} p90={sp[int(.9 * n)]:.1f}")

    # 联合分箱：同一「前车距 × 前车速度」下比较初速，用于区分「公式差异」与「状态差异」
    print(f"\n  联合分箱（前车距 3 m 一档 × 前车速度 3 m/s 一档）：初速均值 / 样本数")
    grid: dict[tuple[int, int], list[float]] = defaultdict(list)
    for (gap, pred_speed), init_speed in triples:
        if gap > 30.0:      # 只看到入口门控附近（>30 m 已是自由流，不参与对比）
            continue
        grid[(int(gap // 3) * 3, int(pred_speed // 3) * 3)].append(init_speed)
    speeds_bins = sorted({k[1] for k in grid})
    header = "    距\\前车速 " + "".join(f"{b:>12}" for b in speeds_bins)
    print(header)
    for gb in sorted({k[0] for k in grid}):
        cells = []
        for sb in speeds_bins:
            vals = grid.get((gb, sb))
            cells.append(f"{statistics.mean(vals):7.2f}/{len(vals):<4d}" if vals and len(vals) >= 8
                         else f"{'—':>12}")
        print(f"    {gb:4d}-{gb + 3:<4d}" + "".join(cells))
    return 0


if __name__ == "__main__":
    sys.exit(main())
