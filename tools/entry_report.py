"""入口/注入对标：一次跑出四个关键指标，用于标定参数扫描。

指标（对齐原版实测出口径，见 README「匝道走廊」与交接文档 §5）：
1. `inject_edge1` / `inject_edge5`：输入路段注入率（辆/s），原版 0.73 / 0.28
2. `entry_avail`：入口可投放车道占比（剔除刚投放的车），原版 73% / —
3. `dwell_p50`：新车从投放到车心越过 15 m 的中位时长，原版 1.9 s / 0.8 s
4. `in_net`：在网车辆均值（300–3600 s），原版 42–49

用法：
    python entry_report.py runs/x.csv [--label X]
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

GATE_POS = 15.0


def load(path: Path) -> tuple[dict[float, list[tuple[int, int, float, str]]], dict[str, float]]:
    """返回 (采样点 -> [(edge, lane, pos, vid)], 车 -> 首现时刻)。"""
    samples: dict[float, list[tuple[int, int, float, str]]] = defaultdict(list)
    first: dict[str, float] = {}
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {name: header.index(name) for name in header}
        pos_col = idx.get("position", idx.get("pos"))
        for row in reader:
            if not row:
                continue
            try:
                edge = int(float(row[idx["edge"]]))
                lane = int(float(row[idx["lane"]]))
                t = round(float(row[idx["sim_time"]]), 4)
                pos = float(row[pos_col])
                vid = row[idx["vehicle_id"]]
            except (ValueError, IndexError):
                continue
            if vid not in first:
                first[vid] = t
            samples[t].append((edge, lane, pos, vid))
    return samples, first


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", type=Path)
    ap.add_argument("--label", default="sim")
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    ap.add_argument("--lanes", default="1:2,5:1", help="edge:lane_num，如 1:2,5:1")
    args = ap.parse_args()

    samples, first = load(args.csv)
    lanes = {}
    for item in args.lanes.split(","):
        e, n = item.split(":")
        lanes[int(e)] = int(n)

    # 每 edge 的注入时刻
    inject: dict[int, dict[int, int]] = {e: defaultdict(int) for e in lanes}
    for vid, t in first.items():
        for e, _ in lanes.items():
            pass
    # 需要 edge 才能归属：从首次样本取 edge
    birth_edge: dict[str, int] = {}
    for t, rows in samples.items():
        for edge, lane, pos, vid in rows:
            if vid not in birth_edge and first.get(vid) == t:
                birth_edge[vid] = edge
    for vid, t in first.items():
        e = birth_edge.get(vid)
        if e in inject:
            inject[e][int(t)] += 1

    print(f"# {args.label}  {args.csv.name}  窗口 {args.t0:g}-{args.t1:g}s")
    ok = True
    for e, _ in lanes.items():
        tot = sum(inject[e].get(t, 0) for t in range(int(args.t0), int(args.t1) + 1))
        rate = tot / max(1, (args.t1 - args.t0))
        print(f"  edge{e} 注入合计 {tot:6d}  = {rate:.3f} 辆/s")

    # 在网车辆
    counts = [len(samples[t]) for t in range(int(args.t0), int(args.t1) + 1) if t in samples]
    if counts:
        print(f"  在网车辆 均值 {statistics.mean(counts):.1f}  p50 {statistics.median(counts):.0f}  max {max(counts)}")

    # 入口可用性 + dwell
    for e, lane_num in lanes.items():
        avail_hist: dict[int, int] = defaultdict(int)
        dwells: list[float] = []
        total = 0
        for t in range(int(args.t0), int(args.t1) + 1):
            prev = samples.get(round(t - 0.1, 4), [])
            head: dict[int, float] = {}
            for edge, lane, pos, vid in prev:
                if edge != e:
                    continue
                if first.get(vid) is not None and int(round(first[vid])) == t:
                    continue
                # 只统计本秒之前已存在的车（含连接器上 tr 的车由原版口径剔除，本侧无 tr 概念）
                est = pos + 1.0
                cur = head.get(lane)
                if cur is None or est < cur:
                    head[lane] = est
            a = sum(1 for lane in range(1, lane_num + 1)
                    if head.get(lane) is None or head[lane] >= GATE_POS)
            avail_hist[a] += 1
            total += 1
        # dwell：每车首次越过 15 m 的时刻 - 首现时刻
        cross: dict[str, float] = {}
        for t in sorted(samples):
            if t < args.t0 or t > args.t1:
                continue
            for edge, lane, pos, vid in samples[t]:
                if edge != e or vid in cross:
                    continue
                if pos >= GATE_POS:
                    cross[vid] = t
        for vid, tc in cross.items():
            t0 = first.get(vid)
            birth = birth_edge.get(vid)
            if t0 is not None and birth == e and tc >= t0:
                dwells.append(tc - t0)
        full = avail_hist.get(lane_num, 0)
        avail_rate = sum(v for k, v in avail_hist.items() if k > 0) / max(1, total)
        print(f"  edge{e} 入口: 有可用车道 {avail_rate:6.1%}  全通({lane_num}道) {full / max(1, total):6.1%}  "
              f"分布 {dict(sorted(avail_hist.items()))}")
        if dwells:
            dwells.sort()
            n = len(dwells)
            print(f"  edge{e} dwell: p50={dwells[n // 2]:.2f}s p75={dwells[int(.75 * n)]:.2f}s "
                  f"mean={statistics.mean(dwells):.2f}s n={n}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
