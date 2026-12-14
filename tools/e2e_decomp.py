#!/usr/bin/env python
"""端到端奖励的分量/位置分解（只读，T-78A）—— 读训练程序的 `windows.jsonl`。

背景
----
端到端（e2e）验收项 `mean_reward` 的带 [−2.5, −1.5] 是原版**好分支**取的（原版 5 次里 2 次在内），
原版分布是 **−3.21 ± 1.22（区间 [−4.608, −1.427]）**。本工具把一次 e2e run 拆成：

    奖励 = Σ_窗口 (speed_reward − congestion_penalty − 1.5 × stop_event_count)

并回答三个问题：① 差异是「全程水平」还是「某段塌」；② **停车事件发生在哪条边/哪条车道**
（`stop_scope='rsu_circle_including_connectors'`，原版的停全在 3→4 连接器内）；③ 合流区在
**同密度下**谁更慢。

数据来源（三方都用同一 schema）：
* 本实现：`runs/b75_e2e/<run>/windows.jsonl`（batch 75 新默认；`runs/b74_e2e/*` 是旧默认）
* 原版：`runs/orig_dist/p700{1,2,3}/*/windows.jsonl`（5 次分布中的拥堵支三份）

口径注意
--------
* `merge_speed_ms` 在 `windows.jsonl` 里是**每个窗口的均值**，直接按窗口平均 ≠ `episodes.csv` 的
  **车样本加权均值**（后者才是验收口径）。本工具两处都打印，判读用 `episodes.csv` 的值。
* 停车事件按 `(edge_id, lane_id, is_transfer)` 聚合：两侧对连接器样本的 `edge` 归属相反
  （原版 `isTransfer=1` 保留上游 edge3；本实现记下游 edge4），但这里直接读事件自带的字段，
  **不跨侧比较 edge 号语义**，只比较「在不在连接器内」与「在哪个车道」。

Usage
-----
    python tools/e2e_decomp.py \
        --col OUR_NEW=runs/b75_e2e/20261214_122508_745003_baseline/windows.jsonl \
        --col OUR_OLD=runs/b74_e2e/20261214_061126_580942_baseline/windows.jsonl \
        --col ORIG1=runs/orig_dist/p7001/20261125_132323_729620_baseline/windows.jsonl

退出码：`0` 正常 / `1` 空输入 / `3` 记录缺必需键（schema 变了）。
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from collections import Counter, defaultdict

__all__ = ["Window", "load", "summarize", "buckets", "stop_locations"]

REQUIRED = ("window_end", "reward", "merge_speed_ms", "stop_event_count",
            "congestion_penalty", "traffic_speed_reward")


class Window:
    """一个 30 s 奖励窗口（只保留本工具用到的字段）。"""

    __slots__ = ("end", "reward", "merge_speed", "merge_veh", "stops", "cong",
                 "speed_r", "stop_events")

    def __init__(self, rec: dict) -> None:
        self.end = float(rec["window_end"])
        self.reward = float(rec["reward"])
        self.merge_speed = rec.get("merge_speed_ms")
        self.merge_veh = rec.get("merge_mean_vehicle_count")
        self.stops = int(rec.get("stop_event_count") or 0)
        self.cong = float(rec.get("congestion_penalty") or 0.0)
        self.speed_r = float(rec.get("traffic_speed_reward") or 0.0)
        self.stop_events = rec.get("stop_events") or []


def load(path: str) -> list[Window]:
    """读 `windows.jsonl`，只取 `event == "window"` 的记录；schema 不符抛 `KeyError`。"""
    out: list[Window] = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            if rec.get("event") != "window":
                continue
            missing = [k for k in REQUIRED if k not in rec]
            if missing:
                raise KeyError(f"{path}: 窗口记录缺键 {missing}")
            out.append(Window(rec))
    return out


def summarize(label: str, rows: list[Window]) -> dict:
    """总账（窗口均值口径；`episodes.csv` 的车样本加权值另见文件头）。"""
    n = len(rows)
    speeds = [r.merge_speed for r in rows if isinstance(r.merge_speed, (int, float))]
    vehs = [r.merge_veh for r in rows if isinstance(r.merge_veh, (int, float))]
    return {
        "label": label,
        "n": n,
        "mean_reward": sum(r.reward for r in rows) / n if n else 0.0,
        "merge_speed_win": statistics.mean(speeds) if speeds else 0.0,
        "merge_veh_win": statistics.mean(vehs) if vehs else 0.0,
        "stops": sum(r.stops for r in rows),
        "cong": sum(r.cong for r in rows),
        "speed_r": sum(r.speed_r for r in rows),
    }


def buckets(rows: list[Window], key: str, width: float) -> dict[int, list[float]]:
    """按 `window_end // width` 分桶取某字段（缺值跳过）。"""
    out: dict[int, list[float]] = defaultdict(list)
    for r in rows:
        value = getattr(r, key)
        if isinstance(value, (int, float)):
            out[int(r.end // width)].append(float(value))
    return out


def stop_locations(rows: list[Window]) -> Counter:
    """停车事件按 `(edge_id, lane_id, is_transfer)` 计数（`stop_events` 为空时退化为 0）。"""
    counts: Counter = Counter()
    for r in rows:
        for ev in r.stop_events:
            counts[(int(ev["edge_id"]), int(ev["lane_id"]), bool(ev["is_transfer"]))] += 1
    return counts


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--col", action="append", required=True, metavar="LABEL=WINDOWS_JSONL")
    ap.add_argument("--bucket", type=float, default=300.0, help="分桶宽度（秒，默认 300）")
    ap.add_argument("--top", type=int, default=8, help="停车位置表打印前 N 行（默认 8）")
    args = ap.parse_args(argv)

    data = []
    for spec in args.col:
        label, _, path = spec.partition("=")
        try:
            rows = load(path)
        except OSError as exc:
            print(f"{label}: 读不到 {path}（{exc}）", file=sys.stderr)
            return 1
        except KeyError as exc:
            print(f"{label}: schema 不合格 —— {exc}", file=sys.stderr)
            return 3
        if not rows:
            print(f"{label}: 无 window 记录", file=sys.stderr)
            return 1
        data.append((label, rows))

    print("== 总账（窗口均值；验收口径是 episodes.csv 的车样本加权值） ==")
    print(f"{'label':10s} {'n':>4s} {'mean_reward':>12s} {'merge_win':>10s} "
          f"{'veh_win':>8s} {'stops':>6s} {'cong':>8s} {'speed_r':>8s}")
    sums = [(label, summarize(label, rows)) for label, rows in data]
    for label, s in sums:
        print(f"{label:10s} {s['n']:4d} {s['mean_reward']:12.4f} {s['merge_speed_win']:10.3f} "
              f"{s['merge_veh_win']:8.3f} {s['stops']:6d} {s['cong']:8.2f} {s['speed_r']:8.2f}")

    print(f"\n== 分桶（{args.bucket:g} s）：合流速度均值 / 车数均值 / 停车事件数 ==")
    for label, rows in data:
        sp = buckets(rows, "merge_speed", args.bucket)
        ve = buckets(rows, "merge_veh", args.bucket)
        st: dict[int, int] = defaultdict(int)
        for r in rows:
            st[int(r.end // args.bucket)] += r.stops
        keys = sorted(sp)
        print(f"  {label}:")
        print("    t_start : " + " ".join(f"{k * args.bucket:5.0f}" for k in keys))
        print("    speed   : " + " ".join(f"{statistics.mean(sp[k]):5.2f}" for k in keys))
        print("    veh     : " + " ".join(
            f"{statistics.mean(ve[k]):5.2f}" if ve[k] else "  -  " for k in keys))
        print("    stops   : " + " ".join(f"{st[k]:5d}" for k in keys))

    print("\n== 停车事件位置（edge, lane, is_transfer）：count ==")
    for label, rows in data:
        loc = stop_locations(rows)
        total = sum(loc.values())
        print(f"  {label}（total {total}，窗口计数 {sum(r.stops for r in rows)}）:")
        for (edge, lane, tr), count in loc.most_common(args.top):
            print(f"    edge{edge} lane{lane} transfer={int(tr)}: {count}")

    print("\n== 合流区「同密度下谁更慢」：按 300 s 桶给 速度/车数 ==")
    for label, rows in data:
        per = defaultdict(list)
        for r in rows:
            if isinstance(r.merge_speed, (int, float)) and isinstance(r.merge_veh, (int, float)):
                per[int(r.end // 300.0)].append((r.merge_speed, r.merge_veh))
        print(f"  {label}:")
        for k in sorted(per):
            sp = [a for a, _ in per[k]]
            ve = [b for _, b in per[k]]
            print(f"    {k * 300:4.0f}-{k * 300 + 300:4.0f}s  v={statistics.mean(sp):5.2f}  "
                  f"veh={statistics.mean(ve):5.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
