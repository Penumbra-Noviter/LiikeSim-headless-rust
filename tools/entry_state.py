"""诊断「上游入口是否被堵住」：统计某条输入路段的入口可用性。

原版与 Rust 两侧 traj CSV 通用（列序不同，脚本自动识别）。

定义（对齐 `LaneDto.isAvailableDepartureForVehicle`：`pos - (L1+L2)/2 < 10`，
L 取 5 m → 车头位置 < 15 m 视为「占住入口」）：

* 每秒末取每条车道的**队首车**（pos 最小）的位置；
* `entry_busy_lanes` = 队首 pos < 15 m 的车道数；
* 汇总：可用车道数分布、队首位置分位数、入口完全堵死（可用=0）的秒数占比。

用法：
    python entry_state.py runs/orig_sock_highM/traj.csv --label ORIG --edge 1 --lane-num 2
    python entry_state.py runs/inject_diag/rs_highM.csv --label RUST --edge 1 --lane-num 2
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import Counter, defaultdict
from pathlib import Path

ENTRY_HEAD_POS = 15.0


def read_columns(header: list[str]) -> dict[str, int]:
    header = [h.strip() for h in header]
    return {name: header.index(name) for name in header}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edge", type=int, default=1)
    ap.add_argument("--lane-num", type=int, default=2)
    ap.add_argument("--t0", type=float, default=0.0, help="统计起点")
    ap.add_argument("--t1", type=float, default=None, help="统计终点")
    args = ap.parse_args()

    # (int_time) -> lane -> min pos
    head: dict[int, dict[int, float]] = defaultdict(dict)
    max_t = 0.0
    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        idx = read_columns(next(reader))
        pos_col = idx.get("position", idx.get("pos"))
        if pos_col is None:
            raise SystemExit("找不到位置列（position / pos）")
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
            max_t = max(max_t, t)
            # 只保留整秒末的样本，避免 0.1 s 采样量放大
            ti = int(round(t))
            if abs(t - ti) > 1e-6:
                continue
            cur = head[ti].get(lane)
            if cur is None or pos < cur:
                head[ti][lane] = pos

    t1 = args.t1 if args.t1 is not None else max_t
    avail_hist: Counter[int] = Counter()
    head_positions: list[float] = []
    busy_secs = 0
    total_secs = 0
    for ti in range(int(args.t0), int(t1) + 1):
        lanes = head.get(ti, {})
        # 该秒 0.1 s 采样的最后一个样本可能缺失：用最近一次观测补齐
        avail = 0
        for lane in range(1, args.lane_num + 1):
            p = lanes.get(lane)
            if p is None:
                avail += 1  # 空车道 → 可投放
                continue
            head_positions.append(p)
            if p >= ENTRY_HEAD_POS:
                avail += 1
        avail_hist[avail] += 1
        total_secs += 1
        if avail == 0:
            busy_secs += 1

    head_positions.sort()
    def q(f: float) -> float:
        if not head_positions:
            return float("nan")
        return head_positions[min(len(head_positions) - 1, int(f * len(head_positions)))]

    print(f"# {args.label}: edge {args.edge} 入口状态，{args.t0:g}-{t1:g}s，车道数 {args.lane_num}")
    print(f"  可用车道数分布: " + "  ".join(f"{k}道:{v}秒({v / total_secs:.1%})"
                                            for k, v in sorted(avail_hist.items())))
    print(f"  入口完全堵死（0 条可用）: {busy_secs} 秒 = {busy_secs / total_secs:.1%}")
    print(f"  队首车位置分位: p10={q(.1):.1f} p50={q(.5):.1f} p90={q(.9):.1f} "
          f"（{ENTRY_HEAD_POS:g} m 以上视为可用）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
