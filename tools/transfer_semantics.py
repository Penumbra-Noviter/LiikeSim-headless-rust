"""核实原版 `isTransfer` 语义：它是「入口 transfer」还是「出口连接器 transfer」。

背景（2026-11-25 踩过的坑）：原版 socket 轨迹里 `is_transfer=1` 的行，`position`
是 **connector 相对里程**（0..conn_len），而 `edge/lane` 仍指向上游路段。
如果不区分这一点，会把「已经在连接器上、正要离开该路段的车」误判成
「还在入口附近、挡住入口的车」，从而得出「原版入口永远有车却仍能注入」的反向结论。

判定方法：
* 逐车取**首次出现**的那一行，看它的 `edge` 与 `is_transfer`；
  - 若源路段（无上游连接的输入路段）首次出现时 `tr=0` → 说明投放不走 transfer 态；
  - 若经由 connector 进入的路段首次出现时 `tr=1` 且 position 很小 → 说明 tr 表示
    「刚跨过连接器、位置以 connector 里程计」。
* 再统计：`tr=1` 的样本里 position 的分布（应集中在 0..conn_len）与该车所在 edge
  的位置分布（应接近路段末端）。

用法：
    python transfer_semantics.py runs/orig_sock_highM/traj.csv --source-edges 1,5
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
    ap.add_argument("--source-edges", default="1,5", help="无上游连接的输入路段（逗号分隔）")
    ap.add_argument("--sample", type=int, default=3, help="打印几个 tr=1 的转场样例")
    args = ap.parse_args()

    sources = {int(x) for x in args.source_edges.split(",")}
    first: dict[str, tuple[float, int, int, int, float]] = {}
    tr_pos: list[float] = []
    tr_edge_pos: dict[int, list[float]] = defaultdict(list)   # tr 样本所属 edge -> position
    tr_samples: list[tuple[float, str, int, int, float, int]] = []
    prev: dict[str, tuple[float, int, int, int, float]] = {}

    with args.traj.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        header = [h.strip() for h in next(reader)]
        idx = {n: header.index(n) for n in header}
        pos_col = idx.get("position", idx.get("pos"))
        has_tr = "is_transfer" in idx
        if not has_tr:
            raise SystemExit("该轨迹没有 is_transfer 列（Rust 侧 traj 没有此列）")
        for row in reader:
            if not row:
                continue
            try:
                t = round(float(row[idx["sim_time"]]), 4)
                edge = int(float(row[idx["edge"]]))
                lane = int(float(row[idx["lane"]]))
                pos = float(row[pos_col])
                tr = int(float(row[idx["is_transfer"]]))
            except (ValueError, IndexError):
                continue
            vid = row[idx["vehicle_id"]]
            rec = (t, edge, lane, tr, pos)
            if vid not in first:
                first[vid] = rec
            if tr == 1:
                tr_pos.append(pos)
                tr_edge_pos[edge].append(pos)
                if len(tr_samples) < 10_000 and vid in prev and prev[vid][3] == 0:
                    tr_samples.append((t, vid, edge, lane, pos, prev[vid][4]))
            prev[vid] = rec

    print(f"# {args.traj.name}：{len(first)} 辆车，tr=1 样本 {len(tr_pos)} 条")

    # 1) 首次出现时的 tr 状态，按 edge 分组
    by_edge: dict[int, Counter] = defaultdict(Counter)
    for t, edge, lane, tr, pos in first.values():
        by_edge[edge][tr] += 1
    print("\n## 首次出现时的 is_transfer（0=普通车道，1=transfer）")
    for edge in sorted(by_edge):
        c = by_edge[edge]
        tot = sum(c.values())
        mark = "  ← 源路段" if edge in sources else ""
        print(f"  edge {edge}: 共 {tot:5d} 辆，tr=0 {c.get(0, 0):5d}，tr=1 {c.get(1, 0):5d}{mark}")

    # 2) tr 样本的位置分布
    if tr_pos:
        tr_pos.sort()
        n = len(tr_pos)
        print(f"\n## tr=1 样本的 position 分布（connector 相对里程）")
        print(f"  p10={tr_pos[int(.1 * n)]:.2f} p50={tr_pos[n // 2]:.2f} "
              f"p90={tr_pos[int(.9 * n)]:.2f} max={tr_pos[-1]:.2f}")

    # 3) tr=1 出现前一刻该车在本路段的位置（应接近路段末端 = 正在离开）
    if tr_samples:
        print(f"\n## tr 转场样例（前一刻在本路段的 position → tr 时的 position）")
        for t, vid, edge, lane, pos, prev_pos in tr_samples[: args.sample]:
            print(f"  t={t:7.1f} {vid:12s} edge={edge} lane={lane} "
                  f"路段位置 {prev_pos:7.2f} → connector 位置 {pos:6.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
