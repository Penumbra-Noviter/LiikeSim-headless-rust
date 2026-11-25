"""入口门控可用性对拍（严谨口径）。

关键坑（2026-11-25 核实）：原版轨迹里 `is_transfer=1` 的车，`position` 是
**connector 相对里程**（0..conn_len），`edge/lane` 仍是上游路段。
这类车实际上已经脱离了该车道的 `laneVehicleNum` 列表（`ChangeVehicleState`
转入 transfer 时从车道列表移除），**不参与入口占用判定**。
所以统计入口占用时必须剔除 transfer 样本，否则会把「连接器上的车」误判成
「入口有车」，得出完全错误的阈值结论。

判定口径（对齐 `LaneDto.isAvailableDepartureForVehicle`）：
  某车道可投放 ⇔ 车道内没有车的 `pos - (L_new + L_old)/2 < seenDistance(10)`
  本路网 L=5 → 阈值 15 m（pos 为车中心）。

门控发生在整秒 t 开始时。用 t-0.1 的样本前推 0.1 s 估计门控时刻位置。

用法：
    python entry_gate2.py runs/orig_sock_highM/traj.csv --label ORIG --edge 1 --lane-num 2
    python entry_gate2.py runs/inject_diag/rs_highM.csv --label RUST --edge 1 --lane-num 2
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

GATE_POS = 15.0   # SEEN_DISTANCE 10 + (5+5)/2


def load(path: Path, edge: int) -> tuple[dict[float, list[tuple[int, float, str, int]]], dict[str, float]]:
    """返回 (采样点 -> [(lane, pos, vid, is_transfer)], 车 -> 首次出现时刻)。"""
    samples: dict[float, list[tuple[int, float, str, int]]] = defaultdict(list)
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
                if int(float(row[idx["edge"]])) != edge:
                    continue
                t = round(float(row[idx["sim_time"]]), 4)
                lane = int(float(row[idx["lane"]]))
                pos = float(row[pos_col])
                vid = row[idx["vehicle_id"]]
            except (ValueError, IndexError):
                continue
            tr = int(float(row[idx["is_transfer"]])) if "is_transfer" in idx else 0
            if vid not in first:
                first[vid] = t
            samples[t].append((lane, pos, vid, tr))
    return samples, first


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edge", type=int, default=1)
    ap.add_argument("--lane-num", type=int, default=2)
    ap.add_argument("--t0", type=float, default=300.0)
    ap.add_argument("--t1", type=float, default=3600.0)
    ap.add_argument("--every", type=float, default=100.0, help="分段打印的窗口长度")
    args = ap.parse_args()

    samples, first = load(args.traj, args.edge)
    inject: dict[int, int] = defaultdict(int)
    for t in first.values():
        inject[int(t)] += 1

    def gate_avail(t: int) -> int:
        """整秒 t 开始时刻，入口可投放的车道数。"""
        prev = samples.get(round(t - 0.1, 4), [])
        # 该秒将要投放到各车道的新车不算占用（门控先于投放）
        head: dict[int, float] = {}
        for lane, pos, vid, tr in prev:
            if tr == 1:
                continue        # 连接器上的车不占车道
            if int(round(first[vid])) == t:
                continue        # 上一秒刚投放的车仍按上一秒样本算，这里保守剔除
            est = pos + 1.0   # 30 m/s * 0.1 s 上界；用 1 m 保守前推
            cur = head.get(lane)
            if cur is None or est < cur:
                head[lane] = est
        return sum(1 for lane in range(1, args.lane_num + 1)
                   if head.get(lane) is None or head[lane] >= GATE_POS)

    avail_hist: dict[int, int] = defaultdict(int)
    aligned = 0          # 有可用车道却 0 注入的秒
    blocked_but_inj = 0  # 无可用车道却有注入的秒
    total_secs = 0
    per_win: list[tuple[float, float, int, int, int]] = []
    win_inj = 0
    win_avail = 0
    win_start = args.t0
    for t in range(int(args.t0), int(args.t1) + 1):
        a = gate_avail(t)
        n = inject.get(t, 0)
        avail_hist[a] += 1
        total_secs += 1
        win_inj += n
        win_avail += (1 if a > 0 else 0)
        if a > 0 and n == 0:
            aligned += 1
        if a == 0 and n > 0:
            blocked_but_inj += 1
        if (t + 1 - win_start) >= args.every or t == int(args.t1):
            per_win.append((win_start, t + 1, win_inj, win_avail, t + 1 - int(win_start)))
            win_inj = 0
            win_avail = 0
            win_start = t + 1

    print(f"# {args.label}: edge {args.edge} 入口门控（阈值 {GATE_POS:g} m，剔除 transfer 样本），"
          f"{args.t0:g}-{args.t1:g}s")
    for a in range(0, args.lane_num + 1):
        c = avail_hist.get(a, 0)
        print(f"  可用 {a} 道: {c:5d} 秒 ({c / max(1, total_secs):6.1%})")
    tot_inj = sum(inject.get(t, 0) for t in range(int(args.t0), int(args.t1) + 1))
    print(f"  注入合计 {tot_inj} 辆 = {tot_inj / max(1, total_secs):.3f} 辆/s")
    print(f"  有可用车道但 0 注入: {aligned} 秒 ({aligned / max(1, total_secs):.1%})")
    print(f"  无可用车道却仍有注入: {blocked_but_inj} 秒")
    print(f"\n  {'窗口':<14}{'注入':>7}{'辆/s':>8}{'可用秒占比':>12}")
    for lo, hi, inj, av, n in per_win:
        print(f"  {lo:6.0f}-{hi:6.0f}  {inj:7d}{inj / max(1, n):8.3f}{av / max(1, n):12.1%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
