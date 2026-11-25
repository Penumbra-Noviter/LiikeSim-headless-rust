"""按固定窗口统计「注入率 / 驶出率」，用于和原版对拍需求层。

口径（与原版 `VehicleBuilder` 一致的最小集）：一辆车在某条 edge 上的
**首次出现时刻** 记为「该 edge 的到达时刻」。对上游输入 edge（road1、road5）
即注入时刻；对下游 edge（road4）即驶出时刻。

支持两种 traj CSV（列序不同，见交接文档坑 #4）：
* socket 版：sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y
* Rust 版  ：sim_time,vehicle_id,x,y,speed,lane,edge,pos

用法：
    python inject_rate.py runs/orig_sock_highM/traj.csv --label ORIG --edges 1,5,4 --window 120
    python inject_rate.py runs/rs_x.csv --label RUST --edges 1,5,4 --window 120
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path


def detect_layout(header: list[str]) -> dict[str, int]:
    """按表头识别列位置，两种布局都支持。"""
    header = [h.strip() for h in header]
    if "position" in header:
        layout = "socket"
    elif "pos" in header:
        layout = "rust"
    else:
        raise SystemExit(f"无法识别的轨迹表头：{header}")
    idx = {name: header.index(name) for name in header}
    required = {"sim_time", "vehicle_id", "edge", "speed"}
    missing = required - set(idx)
    if missing:
        raise SystemExit(f"{layout} 布局缺少列：{sorted(missing)}")
    return idx


def first_seen_per_edge(path: Path, edges: set[int]) -> dict[int, dict[str, float]]:
    """每个 edge 上每辆车的最早出现时刻。"""
    out: dict[int, dict[str, float]] = {e: {} for e in edges}
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = next(reader)
        idx = detect_layout(header)
        for row in reader:
            if not row:
                continue
            try:
                edge = int(float(row[idx["edge"]]))
            except (ValueError, IndexError):
                continue
            if edge not in edges:
                continue
            t = float(row[idx["sim_time"]])
            vid = row[idx["vehicle_id"]]
            seen = out[edge]
            if vid not in seen:
                seen[vid] = t
    return out


def window_counts(times: list[float], window: float, end: float) -> list[tuple[float, float, int]]:
    """按 [start, start+window) 分桶计数。"""
    n = int(end // window) + 1
    counts = [0] * n
    for t in times:
        k = int(t // window)
        if 0 <= k < n:
            counts[k] += 1
    return [(i * window, (i + 1) * window, c) for i, c in enumerate(counts)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("traj", type=Path)
    ap.add_argument("--label", default="?")
    ap.add_argument("--edges", default="1,5,4")
    ap.add_argument("--window", type=float, default=120.0)
    ap.add_argument("--end", type=float, default=None, help="统计截止时刻（默认取文件内最大时刻）")
    ap.add_argument("--json", type=Path, default=None, help="额外写出 JSON 摘要")
    args = ap.parse_args()

    edges = {int(x) for x in args.edges.split(",") if x.strip()}
    first = first_seen_per_edge(args.traj, edges)
    end = args.end
    if end is None:
        end = max((t for d in first.values() for t in d.values()), default=0.0)

    summary: dict[str, object] = {"label": args.label, "traj": str(args.traj), "window_s": args.window,
                                  "end_s": end, "edges": {}}
    print(f"# {args.label}  {args.traj.name}  窗口 {args.window:g}s  截止 {end:g}s")
    for edge in sorted(edges):
        times = list(first[edge].values())
        buckets = [c for _, _, c in window_counts(times, args.window, end)]
        # 取有车的窗口（去掉尾部空窗）算均值
        active = [c for c in buckets if c > 0]
        mean_active = sum(active) / len(active) if active else 0.0
        print(f"\n## edge {edge}: 总 {len(times)} 辆，有车窗口 {len(active)} 个，"
              f"窗口均值 {mean_active:.1f} 辆/{args.window:g}s = {mean_active / args.window:.3f} 辆/s")
        print("   窗口计数: " + " ".join(str(c) for c in buckets))
        summary["edges"][str(edge)] = {"total": len(times), "buckets": buckets,
                                       "mean_per_window": mean_active,
                                       "veh_per_s": mean_active / args.window}
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n摘要已写入 {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
