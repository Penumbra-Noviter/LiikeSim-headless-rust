"""入口门控对拍：把「上一秒末入口状态」与「本秒注入辆数」做成列联表。

目的：判断差异来自「入口门控规则」还是「入口前是否真被堵住」。

每一步的口径：
* `avail[t]` = t 秒末（traj 采样点）该 edge 上**队首位置 >= 15 m** 的车道数（空车道算可用）；
* `inject[t]` = 在 t 秒**首次出现在该 edge** 的车辆数。

若两侧 `inject|avail` 的分布一致，说明门控等价，差异在入口排队本身；
若原版出现 `avail=0` 却仍注入，则说明门控口径判断错了。

用法：
    python entry_gate.py runs/orig_sock_highM/traj.csv --label ORIG --edge 1 --lane-num 2
    python entry_gate.py runs/inject_diag/rs_highM.csv --label RUST --edge 1 --lane-num 2
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

ENTRY_HEAD_POS = 15.0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edge", type=int, default=1)
    ap.add_argument("--lane-num", type=int, default=2)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    args = ap.parse_args()

    head: dict[int, dict[int, float]] = defaultdict(dict)   # 秒 -> 车道 -> 最小 pos
    first: dict[str, float] = {}                            # 车 -> 首次出现在该 edge 的时刻
    born: dict[int, set[int]] = defaultdict(set)            # 秒 -> 该秒刚投放的车道集合
    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {name: header.index(name) for name in header}
        pos_col = idx.get("position", idx.get("pos"))
        for row in reader:
            if not row:
                continue
            try:
                if int(float(row[idx["edge"]])) != args.edge:
                    continue
                t = float(row[idx["sim_time"]])
                lane = int(float(row[idx["lane"]]))
                pos = float(row[pos_col])
            except (ValueError, IndexError):
                continue
            vid = row[idx["vehicle_id"]]
            new_born = vid not in first
            if new_born:
                first[vid] = t
            ti = int(round(t))
            if abs(t - ti) <= 1e-6:
                if new_born:
                    # 该秒刚投放：位置还在入口处，属于「本秒注入的结果」而非上一秒末的占用
                    born[ti].add(lane)
                    continue
                cur = head[ti].get(lane)
                if cur is None or pos < cur:
                    head[ti][lane] = pos

    inject: dict[int, int] = defaultdict(int)
    for t in first.values():
        inject[int(t)] += 1

    # 车辆投放当秒的样本已跳过（它显示的是「本秒注入的结果」，位置还在入口附近）。
    # 门控在整秒边界**先于**车辆移动执行，因此用「本秒末样本中非本秒新车」的队首位置
    # 近似门控时刻状态（误差 ≈ 1 个 0.1 s 步）。
    table: dict[tuple[int, int], int] = defaultdict(int)
    for t in range(int(args.t0), int(args.t1) + 1):
        lanes = head.get(t, {})
        avail = sum(1 for lane in range(1, args.lane_num + 1)
                    if lanes.get(lane) is None or lanes[lane] >= ENTRY_HEAD_POS)
        table[(avail, inject.get(t, 0))] += 1

    print(f"# {args.label}: edge {args.edge} 门控列联表（行=入口可用车道数，列=本秒注入辆数），"
          f"{args.t0:g}-{args.t1:g}s")
    cols = sorted({c for _, c in table})
    print("        " + "".join(f"{c:>7d}" for c in cols) + "    合计")
    for avail in range(0, args.lane_num + 1):
        row = [table.get((avail, c), 0) for c in cols]
        total = sum(row)
        print(f"  {avail}道:  " + "".join(f"{v:>7d}" for v in row) + f"{total:>8d}")
    print("  合计:  " + "".join(f"{sum(table.get((a, c), 0) for a in range(args.lane_num + 1)):>7d}"
                                for c in cols))
    total_inj = sum(c * n for (_, c), n in table.items())
    zero = sum(n for (a, _), n in table.items() if a == 0)
    print(f"\n  总注入 {total_inj} 辆 / {args.t1 - args.t0:g} s = {total_inj / (args.t1 - args.t0):.3f} 辆/s")
    print(f"  入口全堵（avail=0）的秒数占比 {zero / max(1, sum(table.values())):.1%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
