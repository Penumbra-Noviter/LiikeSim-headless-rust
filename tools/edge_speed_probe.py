#!/usr/bin/env python
"""边内速度水平探针（只读）：自由流速度差 vs 跟驰态速度差（批次 55）。

问题：同密度下本实现每条边都慢 **1.1–2.0 m/s**（edge1 9.02 vs 10.45、edge2 8.97 vs 10.97、
edge3 9.27 vs 10.38，批次 51A）。但两侧前车净距 p50 几乎相同（22.4/20.9、21.2/22.7、20.4/20.5 m），
所以「净距分布差」解释不了速度差 —— 必须看**同一间隙下的速度**。
本探针把速度差拆成两层，两层判据互斥（spec §3）：
- **Gate F 自由流**：无前车（前方 100 m 内无车）的车，我们是否本来就更慢 ⇒ 速度上限/期望速度差；
- **Gate C 跟驰态**：同 `(间隙, 前车速度)` 格内是否更慢 ⇒ 跟驰/期望速度在跟随态有差；
  两者都不成立 ⇒ 结构差（配比不同）。

口径
----
- 窗口 `[600, 3600] s`（与批次 51/52/53 的探针同源，便于对表）。
- **只取路段样本**：剔除连接器（本实现 `pos < 0`、原版 `is_transfer=1`），两侧同口径。
- 「前车」= **同 edge 同 lane** 上 `pos` 更大的最近一辆（与原版 `calculateSafeInitSpeed` 的取法一致；
  这里不跨车道看前车，所以 edge1/2 的多车道里「无前车」不等于「无影响」——判读时要记得）。
- 间隙 = `前车 pos − 本车 pos − 车长和/2`（同 `VehicleManagement.java:357` 的口径）。
- 自由流样本 = 前方 100 m 内**没有**车（含「本车是该车道最前一辆」）。

预注册判据（spec §3，写死）
----------------------------
- 阈值统一 `1.0 m/s`（分辨率下限，不许事后调）。
- **Gate F**：edge1/2/3 的自由流均速，`≥2 条边 Δ ≤ −1.0` ⇒ 判 **H-F**；三条边全部 `|Δ| < 1.0` ⇒ 进 Gate C。
- **Gate C**：edge1/2/3 的 `(间隙 × 前车速度)` 格内均速，可比格（两侧 n ≥ 30）中 `≥ 半数 Δ ≤ −1.0`
  ⇒ 判 **H-C**；全部 `|Δ| < 1.0` ⇒ 判 **H-S**（结构差）。
- Gate 里**不含** `1 − 我们/原版` 形式的指数。

用法
----
    python tools/edge_speed_probe.py runs/b37_stopped_hold.csv:B37 runs/orig_sock_highM/traj.csv:ORIG

`path:label` 可重复传；**第 1 个 = 本实现、第 2 个 = 原版**。
退出码：`0` 跑通 / `1` 轨迹为空 / `2` 文件读不到 / `3` 表头缺必需列或布局无法判定。
"""

from __future__ import annotations

import argparse
import os
import sys
from collections import defaultdict

from flow_compare import load

__all__ = ["analyse", "report", "gate_free", "gate_cell", "main"]

REQUIRED_COLS = ("sim_time", "vehicle_id", "x", "y", "speed", "lane", "edge")
POS_COLS = ("pos", "position")
EXTRA_COLS = ("pos", "position", "is_transfer")
T0, T1 = 600.0, 3600.0
EDGES = (1, 2, 3, 4)
CAR_LEN = 5.0
FREE_GAP = 100.0  # m，自由流判据：前方此距离内无车
DV = 1.0  # m/s，统一阈值（spec §3.3）
MIN_CELL = 30  # 2-D 格可比地板（spec §3.2）
MIN_FREE = 500  # 自由流样本地板（spec §3.3）
GAP_BUCKETS = ((5.0, 10.0), (10.0, 15.0), (15.0, 20.0), (20.0, 25.0),
               (25.0, 30.0), (30.0, 40.0), (40.0, 1e9))
VLEAD_BUCKETS = ((0.0, 3.0), (3.0, 6.0), (6.0, 9.0), (9.0, 12.0), (12.0, 1e9))


def _fmt(v: float | None, digits: int = 2) -> str:
    """格式化；`None` → `n/a`。"""
    return "n/a" if v is None else f"{v:.{digits}f}"


def _split_row(r: tuple, orig_layout: bool) -> tuple:
    """拆行成 `(vid, speed, lane, edge, pos, is_conn)`（口径同批次 51/52 探针）。"""
    _t, vid, _x, _y, sp, lane, edge, pos, position, tr = r
    is_conn = (tr == 1.0) if tr is not None else (pos is not None and pos < 0.0)
    raw = (position if position is not None else 0.0) if orig_layout else \
          (pos if pos is not None else 0.0)
    return vid, sp, int(lane), int(edge), raw, is_conn


def analyse(rows: list[tuple]) -> dict:
    """按边统计自由流速度、间隙曲线与 `(间隙 × 前车速度)` 格（口径见模块 docstring）。"""
    if not rows:
        return {"error": "empty trajectory (no parsable rows)"}
    orig_layout = any(r[8] is not None for r in rows[:2000])
    by_t: dict[float, list[tuple]] = defaultdict(list)
    for r in rows:
        by_t[round(r[0], 1)].append(r)
    times = sorted(t for t in by_t if T0 <= t <= T1)

    free_v: dict[int, list[float]] = defaultdict(list)
    foll_v: dict[int, list[float]] = defaultdict(list)
    gap_v: dict[tuple[int, int], list[float]] = defaultdict(list)
    cells: dict[str, list[float]] = defaultdict(list)
    n_by_edge: dict[int, int] = defaultdict(int)

    for t in times:
        lanes: dict[tuple[int, int], list[tuple[float, float]]] = defaultdict(list)
        for r in by_t[t]:
            vid, sp, lane, edge, pos, is_conn = _split_row(r, orig_layout)
            if is_conn or pos < 0.0 or sp is None or edge not in EDGES:
                continue
            lanes[(edge, lane)].append((pos, sp))
        for (edge, _lane), vs in lanes.items():
            vs.sort(key=lambda z: z[0])
            for i, (pos, sp) in enumerate(vs):
                n_by_edge[edge] += 1
                if i + 1 >= len(vs):
                    free_v[edge].append(sp)  # 本车道最前一辆 ⇒ 无前车
                    continue
                lead_pos, lead_v = vs[i + 1]
                gap = lead_pos - pos - CAR_LEN
                if gap <= FREE_GAP and lead_v < 1e8:
                    pass
                if gap > FREE_GAP:
                    free_v[edge].append(sp)
                    continue
                foll_v[edge].append(sp)
                gb = next((b for b in GAP_BUCKETS if b[0] <= gap < b[1]), None)
                if gb is not None:
                    gap_v[(edge, int(gb[0]))].append(sp)
                    vb = next((b for b in VLEAD_BUCKETS if b[0] <= lead_v < b[1]), None)
                    if vb is not None:
                        cells[f"e{edge}|g{gb[0]:g}-{'inf' if gb[1] > 1e8 else f'{gb[1]:g}'}"
                              f"|v{vb[0]:g}-{'inf' if vb[1] > 1e8 else f'{vb[1]:g}'}"].append(sp)

    mean = lambda xs: (sum(xs) / len(xs)) if xs else None
    return {
        "span_s": (rows[0][0], rows[-1][0]), "n_rows": len(rows), "n_frames": len(times),
        "orig_layout": orig_layout,
        "n_by_edge": dict(sorted(n_by_edge.items())),
        "free": {e: {"n": len(v), "v": mean(v)} for e, v in sorted(free_v.items())},
        "foll": {e: {"n": len(v), "v": mean(v)} for e, v in sorted(foll_v.items())},
        "gap": {f"e{e}|g{g}": {"n": len(v), "v": mean(v)}
                for (e, g), v in sorted(gap_v.items())},
        "cells": {k: {"n": len(v), "v": mean(v)} for k, v in sorted(cells.items())},
        "residual": _residual(by_t, times, orig_layout),
    }


def _residual(by_t: dict, times: list[float], orig_layout: bool) -> dict:
    """**一步残差**：用上一帧的 `(v, gap, 前车速度)` 按 `_follow` 预测本帧速度，残差 = 实测 − 预测。

    这条是「跟驰公式是否被忠实执行」的最直接判据：若某侧残差的 |中位| ≈ 0，说明该侧的速度链
    输出的就是跟进公式的结果；若系统性偏离，说明该侧**在公式之外还有别的约束/覆写**。
    （`_follow` 是 `follow_speed_with_extra` 的逐字复刻，见 `merge_capacity_probe`。）
    """
    import merge_capacity_probe as _m  # 局部 import：避免模块级循环依赖
    prev: dict[str, tuple[float, float, float]] = {}
    res: dict[int, list[float]] = defaultdict(list)
    for t in times:
        lanes: dict[tuple[int, int], list[tuple[float, float, str]]] = defaultdict(list)
        for r in by_t[t]:
            vid, sp, lane, edge, pos, is_conn = _split_row(r, orig_layout)
            if is_conn or pos < 0.0 or sp is None or edge not in EDGES:
                continue
            lanes[(edge, lane)].append((pos, sp, vid))
        for (edge, _lane), vs in lanes.items():
            vs.sort(key=lambda z: z[0])
            for i, (pos, sp, vid) in enumerate(vs):
                if i + 1 >= len(vs):
                    continue
                gap = vs[i + 1][0] - pos - CAR_LEN
                if gap > FREE_GAP:
                    continue
                p = prev.get(vid)
                if p is not None:
                    res[edge].append(sp - _m._follow(p[0], p[1], p[2], 0.0, 0.1))
                prev[vid] = (sp, gap, vs[i + 1][1])
    out = {}
    for e, v in res.items():
        if not v:
            continue
        a = sorted(abs(x) for x in v)
        out[e] = {"n": len(v), "mean": sum(v) / len(v),
                  "abs_med": a[len(a) // 2], "abs_p90": a[min(len(a) - 1, int(0.9 * len(a)))]}
    return dict(sorted(out.items()))


def gate_free(ours: dict, orig: dict) -> dict:
    """Gate F（spec §3.1）：自由流速度差。"""
    rows, n_slow, n_ok = [], 0, 0
    for e in (1, 2, 3):
        o, r = ours["free"].get(e, {}), orig["free"].get(e, {})
        delta = None
        if o.get("v") is not None and r.get("v") is not None:
            delta = o["v"] - r["v"]
        ok = o.get("n", 0) >= MIN_FREE and r.get("n", 0) >= MIN_FREE
        if ok and delta is not None:
            n_ok += 1
            if delta <= -DV:
                n_slow += 1
        rows.append({"edge": e, "n_ours": o.get("n", 0), "n_orig": r.get("n", 0),
                     "v_ours": o.get("v"), "v_orig": r.get("v"), "delta": delta,
                     "comparable": ok})
    if n_ok < 2:
        verdict, which = f"自由流样本不足（可比边 {n_ok} < 2）⇒ 不推进", "样本不足"
    elif n_slow >= 2:
        verdict = ("H-F 自由流上限差：无前车时我们本来就更慢 ⇒ 下一票查速度上限/期望速度链"
                   "（车道限速 30 / 车型 maxSpeed 33.33 / VSL 写 type_max_speed）")
        which = "H-F"
    elif all(abs(x["delta"]) < DV for x in rows if x["comparable"]):
        verdict, which = "自由流无差 ⇒ 进 Gate C（同间隙下的速度）", "进 Gate C"
    else:
        verdict, which = "混合 ⇒ 如实报每边，方向不推进", "混合"
    return {"which": which, "verdict": verdict, "rows": rows,
            "n_comparable": n_ok, "n_slow": n_slow}


def gate_cell(ours: dict, orig: dict) -> dict:
    """Gate C（spec §3.2）：同 (间隙, 前车速度) 格内的速度差。"""
    co, cr = ours["cells"], orig["cells"]
    rows = []
    for key in co:
        o, r = co[key], cr.get(key, {"n": 0, "v": None})
        delta = None
        if o["v"] is not None and r["v"] is not None:
            delta = o["v"] - r["v"]
        rows.append({"key": key, "n_ours": o["n"], "n_orig": r["n"],
                     "v_ours": o["v"], "v_orig": r["v"], "delta": delta,
                     "comparable": o["n"] >= MIN_CELL and r["n"] >= MIN_CELL})
    comp = [x for x in rows if x["comparable"] and x["delta"] is not None]
    big = [x for x in comp if x["delta"] <= -DV]
    within = [x for x in comp if abs(x["delta"]) < DV]
    if len(comp) < 2:
        verdict, which = f"样本不足（可比格 {len(comp)} < 2）", "样本不足"
    elif len(big) * 2 >= len(comp):
        verdict = "H-C 跟驰态差：同 (间隙, 前车速度) 下我们更慢 ⇒ 下一票查跟驰/期望速度"
        which = "H-C"
    elif len(within) == len(comp):
        verdict = "H-S 结构差：同格内速度一致 ⇒ 差在配比，下一票查「为什么我们更聚簇」"
        which = "H-S"
    else:
        verdict, which = "混合 ⇒ 如实报每格，方向不推进", "混合"
    return {"which": which, "verdict": verdict, "rows": rows,
            "n_comparable": len(comp), "n_big": len(big), "n_within": len(within)}


def report(label: str, st: dict) -> None:
    """打印一个生产者的明细。"""
    print(f"=== {label} ===")
    print(f"  span {st['span_s'][0]:g}..{st['span_s'][1]:g}s  rows={st['n_rows']}"
          f"  frames={st['n_frames']}  layout={'原版 socket' if st['orig_layout'] else '本实现'}")
    print(f"  {'边':>4s} {'样本':>8s} {'自由车 n':>9s} {'自由车速度':>10s}"
          f" {'跟驰 n':>9s} {'跟驰速度':>9s}")
    for e in EDGES:
        f, c = st["free"].get(e, {}), st["foll"].get(e, {})
        print(f"  edge{e:<2d} {st['n_by_edge'].get(e,0):8d} {f.get('n',0):9d}"
              f" {_fmt(f.get('v')):>10s} {c.get('n',0):9d} {_fmt(c.get('v')):>9s}")
    print(f"  [{label}] " + "  ".join(
        f"e{e}_free={_fmt(st['free'].get(e,{}).get('v'))}"
        f"/foll={_fmt(st['foll'].get(e,{}).get('v'))}" for e in (1, 2, 3)))
    if st.get("residual"):
        print("  一步残差（实测 − `_follow` 预测；|中位| ≈ 0 = 速度链输出的就是公式值）")
        for e, r in st["residual"].items():
            print(f"    edge{e}: n={r['n']:7d} mean={r['mean']:+.3f}"
                  f"  |残差| 中位={r['abs_med']:.3f}  p90={r['abs_p90']:.3f}")


def _split_arg(arg: str) -> tuple[str, str]:
    """把 `path:label` 拆开；整串是存在的路径时优先。"""
    if os.path.exists(arg):
        return arg, ""
    path, sep, label = arg.rpartition(":")
    if sep and path and label and not label.lower().endswith((".csv", ".txt")):
        return path, label
    return arg, ""


def _header(path: str) -> list[str]:
    """读 CSV 表头。"""
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        return [c.strip() for c in fh.readline().split(",") if c.strip()]


def main(argv: list[str] | None = None) -> int:
    """命令行入口；返回退出码（0 跑通 / 1 空轨迹 / 2 读不到 / 3 缺列或布局不明）。"""
    ap = argparse.ArgumentParser(description="边内速度水平探针（只读，两侧同口径并排）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    ap.add_argument("csvs", nargs="+", metavar="path[:label]",
                    help="轨迹 CSV（第 1 个=本实现、第 2 个=原版）")
    args = ap.parse_args(argv)
    stats: list[tuple[str, dict]] = []
    for arg in args.csvs:
        path, label = _split_arg(arg)
        label = label or os.path.basename(path)
        try:
            head = _header(path)
        except OSError as exc:
            print(f"{label}: 读不到 {path}: {exc}", file=sys.stderr)
            return 2
        missing = [c for c in REQUIRED_COLS if c not in head]
        if missing:
            print(f"{label}: {path} 表头缺必需列 {missing}（现有列={head}）", file=sys.stderr)
            return 3
        pos_cols = [c for c in POS_COLS if c in head]
        if len(pos_cols) != 1:
            print(f"{label}: {path} 位置列须恰好一个（现有 {pos_cols}），无法判定布局",
                  file=sys.stderr)
            return 3
        try:
            rows = load(path, extra_cols=EXTRA_COLS)
        except OSError as exc:
            print(f"{label}: 读不到 {path}: {exc}", file=sys.stderr)
            return 2
        st = analyse(rows)
        if "error" in st:
            print(f"{label}: {st['error']}", file=sys.stderr)
            return 1
        report(label, st)
        stats.append((label, st))
    if len(stats) >= 2:
        ours, orig = stats[0][1], stats[1][1]
        gf = gate_free(ours, orig)
        print("=== Gate F 自由流速度（前方 100 m 无车）===")
        print(f"{'边':>4s} {'n我们':>8s} {'n原版':>8s} {'v我们':>8s} {'v原版':>8s} {'Δ':>7s}  可比")
        for x in gf["rows"]:
            print(f"edge{x['edge']:<2d} {x['n_ours']:8d} {x['n_orig']:8d}"
                  f" {_fmt(x['v_ours']):>8s} {_fmt(x['v_orig']):>8s}"
                  f" {_fmt(x['delta']):>7s}  {'✓' if x['comparable'] else '·'}")
        print(f"[gate-free] 可比边={gf['n_comparable']}  我们低 ≥{DV:g} 的={gf['n_slow']}"
              f"  判定={gf['which']}  => {gf['verdict']}")
        gc = gate_cell(ours, orig)
        print("=== Gate C 同 (间隙 × 前车速度) 格内速度 ===")
        print(f"{'格':>26s} {'n我们':>7s} {'n原版':>7s} {'v我们':>8s} {'v原版':>8s} {'Δ':>7s}  可比")
        for x in gc["rows"]:
            if x["n_ours"] == 0 and x["n_orig"] == 0:
                continue
            print(f"{x['key']:>26s} {x['n_ours']:7d} {x['n_orig']:7d}"
                  f" {_fmt(x['v_ours']):>8s} {_fmt(x['v_orig']):>8s}"
                  f" {_fmt(x['delta']):>7s}  {'✓' if x['comparable'] else '·'}")
        print(f"[gate-cell] 可比格={gc['n_comparable']}  我们低 ≥{DV:g} 的={gc['n_big']}"
              f"  在阈值内={gc['n_within']}  判定={gc['which']}  => {gc['verdict']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
