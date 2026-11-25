"""入口放行容量：同车道相邻两次投放的时间间隔分布。

这是判断「入口门控容量」最直接的观测量，不依赖任何关于 transfer / 占用列表的推断：

* 若某车道的最短间隔 = 1 s → 该车道每秒都能放一辆，容量 ≈ 1 辆/s/车道；
* 若最短间隔 = 2 s → 容量 ≈ 0.5 辆/s/车道。

两侧都用同一口径（每车在目标 edge 上的首次出现时刻）。Rust 侧 traj 没有
`is_transfer` 列，本脚本只用 edge/lane/sim_time，因此两侧通用。

用法：
    python admit_gap.py runs/orig_sock_highM/traj.csv --label ORIG --edge 1
    python admit_gap.py runs/x.csv --label RUST --edge 1
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edge", type=int, default=1)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    args = ap.parse_args()

    births: dict[int, list[float]] = defaultdict(list)   # lane -> [出生时刻]
    seen: set[str] = set()
    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {n: header.index(n) for n in header}
        for row in reader:
            if not row:
                continue
            try:
                if int(float(row[idx["edge"]])) != args.edge:
                    continue
                t = round(float(row[idx["sim_time"]]), 4)
                lane = int(float(row[idx["lane"]]))
            except (ValueError, IndexError):
                continue
            vid = row[idx["vehicle_id"]]
            if vid in seen:
                continue
            seen.add(vid)
            if args.t0 <= t <= args.t1:
                births[lane].append(t)

    print(f"# {args.label}: edge {args.edge} 同车道投放间隔（{args.t0:g}-{args.t1:g}s）")
    all_gaps: list[float] = []
    for lane in sorted(births):
        ts = sorted(births[lane])
        gaps = [round(b - a, 3) for a, b in zip(ts, ts[1:])]
        if not gaps:
            continue
        all_gaps.extend(gaps)
        c = Counter(gaps)
        common = " ".join(f"{g:g}s:{n}" for g, n in sorted(c.items())[:6])
        print(f"  lane {lane}: 投放 {len(ts):4d} 辆，间隔 min={min(gaps):.1f}s "
              f"p10={sorted(gaps)[int(.1 * len(gaps))]:.1f}s p50={statistics.median(gaps):.1f}s  "
              f"分布前 6: {common}")
        # 由最短间隔反推每车道容量上限
        print(f"           → 每车道容量上限 ≈ {1.0 / max(min(gaps), 1e-9):.2f} 辆/s")
    if all_gaps:
        gaps = sorted(all_gaps)
        n = len(gaps)
        print(f"\n  合并: n={n} min={gaps[0]:.1f}s p1={gaps[int(.01 * n)]:.1f}s "
              f"p5={gaps[int(.05 * n)]:.1f}s p25={gaps[int(.25 * n)]:.1f}s p50={gaps[n // 2]:.1f}s")
        for thr in (1.0, 1.5, 2.0):
            share = sum(1 for g in gaps if g < thr) / n
            print(f"  间隔 < {thr:g}s 的比例: {share:.1%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
