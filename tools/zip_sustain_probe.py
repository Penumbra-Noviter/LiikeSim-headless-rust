#!/usr/bin/env python
"""停驶尾巴的帧序归因探针（只读，两侧同口径）。

问题：本实现（B37 默认）的停车 dwell 有明显长尾（p99 = 2.80 s、>=2 s 占 6.1%），
而原版停车**恰好等于停稳计时器长度**（1.00–1.10 s、>=2 s = 0%）。本探针把「停了几次」
拆到「每一段连续停驶的帧序上，车是被真队列挡住，还是被跨车道约束按住而伙伴其实在动」，
并给出「合流站对已停驶 >=N 帧的车不再压 0」这条候选规则的**离线绑定率下界**。

口径（**先落盘再测量**；与 `tools/stop_dwell.py` 一致，否则两次探针数字不可比）
--------------------------------------------------------------------------
- **停驶段** = 同一 `vehicle_id` 连续若干帧满足 `speed < 0.1 m/s`；采样 `dt = 0.1 s`；
  **帧序从 1 起算**（段内第 1 帧 = 停车第一帧）。段在「该车出现且 `speed >= 0.1`」、
  「该车相邻帧间隔 > 0.5 s（数据断点）」或「数据结束」处终止。
- **计时器钉住期 = 段内帧 1–9，第 10 帧起沉默**（源码事实：`PedestrianYieldAdvisorImpl`
  停稳帧计数 1..9 返回 `0.0`、10 起不再钉）。故「>=10 帧」段里第 10 帧及以后的速度
  **不可能**由计时器解释 —— 这是尾巴判读的**前提**，不是结论。
- **速度**：优先用 CSV 的 `speed` 列；缺失时按 `stop_dwell.py` 同法由帧间位移派生
  （`0 < dt <= 0.5` 且位移 `< 50 m`）。
- **(edge, lane) 一律用 `flow_compare.classify()` 几何分类**，**两侧同口径**（不读 CSV 的
  `lane`/`edge` 列）。理由：连接器样本两侧归属相反（`CODE_WIKI.md` §8.3：原版记上游 + 正进度、
  本实现记下游 + 负里程），只有几何分类器在两侧指同一块地面。`edge == 0`（几何上落在路网
  各 x 带之外）的帧**不进任何统计**。
- **「前方」= 同一 `edge` 上更大的 `x`**（本路网 edge 1→4 与 ramp edge5 均沿 +x 行驶）。
- **`real_queue`**（真排队）= 同一 `(edge, lane)` 上**前方** `0 < dx <= 15 m` 内存在
  `speed <= 0.5 m/s` 的车。`not_real_queue` 反之（含「前方无车」）。
- **`gate`**（候选规则的绑定率）= 同一 `edge` 上**别的 lane** 前方 `0 < dx <= 15 m` 内有
  `speed > 0.5 m/s` 的车，**且**同 `(edge, lane)` 前后 `|dx| <= 15 m` 内无 `speed <= 0.5 m/s` 的车。
  比 `real_queue` 更严（前后都看），故它是**下界**而非估计值。
- **一切离线量都是下界**，不是精确值：运行时合流队列的 gap 与离线观测之间存在已实测偏差
  （批次 35：运行时 gap < 离线 gap），离线重建只会**低估**约束的绑定程度。

判据（对应 spec §4/§5 的 A1 / A2 / C1 / B1，全部可能落在否证区间）
------------------------------------------------------------------
- **A1**：帧序口径自洽 —— 按帧数切（`>=10/15/20` 帧）与按 CSV 时间戳切（`>=1.0/1.5/2.0 s`）
  的段数必须一致；不一致且 `gap_splits > 0` 说明采样有断点，该测量作废。
  ⚠ 该自洽式在 `gap_splits = 0` 时**构造上必然相等**（`dur ≡ 帧数 × dt`），只能证明采样连续，
  不是「帧序口径正确」的独立证据。
  ⚠ **字面 A1 式（票面 / spec §4）拿 `>=10 帧` 与 `>=2 s` 比**：两者隔着计时器长度
  （10 帧 = 1.0 s）⇒ 只要有 **10–19 帧**的段，该式就必假（实测 298 段正好 10 帧）。
  本探针把两个式子都打印，判读以「口径自洽」式 + `gap_splits` 为准。
- **A2 / H-A**：段内第 `>=10 / >=15 / >=20` 帧上 `not_real_queue` 的占比 >= 50% ⇒ H-A 成立
  （尾巴不是真队列）；< 30% ⇒ 否证。
- **C1 / Gate 0**：`>=20` 帧段尾部帧上 `gate` 的占比 >= 10% ⇒ T-50B 开工；< 5% ⇒ 本批收口、
  开关不落地；5–10% ⇒ 交用户裁决。**主判据取 `>=20` 帧切点**：`>=10` 帧切点被「恰好计时器
  长度」的停车污染（B37 实测 427 段里 298 段正好 10 帧），那不是尾巴。
- **B1 / H-B**：直行（通过）车道 = **3 号路段 1 号车道**，打印两侧该位置起停的段数、
  这些段释放帧的 `real_queue` 占比、释放后 5 步内最大速度 p50。

用法
----
    python tools/zip_sustain_probe.py runs/b37_stopped_hold.csv:B37 runs/orig_sock_highM/traj.csv:ORIG

`path:label` 可重复传；不给 label 时用文件基名。退出码：`0` 全部生产者跑通 /
`1` 轨迹为空（无任何可解析行）/ `2` 文件读不到。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from collections import defaultdict

from flow_compare import classify, load

__all__ = ["analyse", "report", "main"]

HALT_SPEED = 0.1  # m/s，与 stop_dwell.py / 训练侧 StopEventTracker 同阈值
SLOW_SPEED = 0.5  # m/s，real_queue / gate 的「慢车」阈值
WINDOW_M = 15.0  # 队列与跨车道窗口（m）
MAX_FRAME_GAP = 0.5  # s，帧间隔超过此值视为数据断点（段在此终止）
POST_RELEASE_STEPS = 5  # 释放后观察步数
STRAIGHT_LANE = (3, 1)  # 直行（通过）车道：3 号路段 1 号车道
CUT_POINTS = (10, 15, 20)  # 帧序切点
LABEL_SUFFIX_CHARS = (".csv", ".txt")


def _real_queue(x: float, vid: str, lane_rows: list[tuple[float, float, str]]) -> bool:
    """同车道前方 15 m 内是否有慢车（`real_queue` = 真排队）。"""
    for ox, osp, ovid in lane_rows:
        if ovid != vid and 0.0 < ox - x <= WINDOW_M and osp <= SLOW_SPEED:
            return True
    return False


def _gate(
    x: float,
    vid: str,
    lane: int,
    lane_rows: list[tuple[float, float, str]],
    edge_rows: list[tuple[float, float, int, str]],
) -> bool:
    """候选规则的离线绑定判据：同车道前后无慢车 且 跨车道前方有在动的车。"""
    for ox, osp, ovid in lane_rows:
        if ovid != vid and abs(ox - x) <= WINDOW_M and osp <= SLOW_SPEED:
            return False
    for ox, osp, olane, ovid in edge_rows:
        if ovid != vid and olane != lane and 0.0 < ox - x <= WINDOW_M and osp > SLOW_SPEED:
            return True
    return False


def _close(seg: dict, t_release: float | None, rq: bool | None, dt: float) -> dict:
    """结束一段停驶，落盘段长/时长/释放帧状态并返回该段。

    `t_release=None` 表示段由数据断点或数据结束终止（此时释放帧状态未知）。
    """
    t_end = t_release if t_release is not None else seg["t_last"] + dt
    seg["dur"] = round(t_end - seg["t0"], 3)
    seg["release_rq"] = rq
    seg["n"] = len(seg["frames"])
    seg.setdefault("post_max", None)
    return seg


def analyse(rows: list[tuple]) -> dict:
    """把一份轨迹 dump 拆成停驶段的帧序统计（口径见模块 docstring）。"""
    by_time: dict[float, list[tuple]] = defaultdict(list)
    for r in rows:
        by_time[round(r[0], 1)].append(r)
    times = sorted(by_time)
    if not times:
        return {"error": "empty trajectory (no parsable rows)"}
    dt = round(times[1] - times[0], 3) if len(times) > 1 else 0.1

    prev_pos: dict[str, tuple[float, float, float]] = {}
    open_seg: dict[str, dict] = {}
    pending: dict[str, dict] = {}
    segments: list[dict] = []
    gap_splits = 0

    for t in times:
        lanes: dict[tuple[int, int], list[tuple[float, float, str]]] = defaultdict(list)
        edges: dict[int, list[tuple[float, float, int, str]]] = defaultdict(list)
        frame: list[tuple[str, float, float, int, int]] = []
        for (_t, vid, x, y, sp, _lane, _edge) in by_time[t]:
            if sp is None:
                pp = prev_pos.get(vid)
                if pp is not None:
                    px, py, pt = pp
                    d = math.hypot(x - px, y - py)
                    gap = t - pt
                    if 0 < gap <= MAX_FRAME_GAP and d < 50:
                        sp = d / gap
            prev_pos[vid] = (x, y, t)
            if sp is None:
                continue
            edge, lane = classify(x, y)
            if edge == 0:  # 几何上落在各 x 带之外：不进任何统计
                continue
            frame.append((vid, x, sp, edge, lane))
            lanes[(edge, lane)].append((x, sp, vid))
            edges[edge].append((x, sp, lane, vid))

        for (vid, x, sp, edge, lane) in frame:
            lane_rows = lanes[(edge, lane)]
            # ① 释放后观察窗（本帧速度计入上一段「释放后 5 步」）
            pend = pending.get(vid)
            if pend is not None:
                pend["max"] = max(pend["max"], sp)
                pend["left"] -= 1
                if pend["left"] <= 0:
                    pend["seg"]["post_max"] = pend["max"]
                    del pending[vid]
            # ② 数据断点：停驶段不跨断点延续
            seg = open_seg.get(vid)
            if seg is not None and t - seg["t_last"] > MAX_FRAME_GAP:
                segments.append(_close(seg, None, None, dt))
                del open_seg[vid]
                gap_splits += 1
                seg = None
            if sp < HALT_SPEED:
                if seg is None:
                    seg = {"t0": t, "t_last": t, "edge": edge, "lane": lane, "frames": []}
                    open_seg[vid] = seg
                seg["t_last"] = t
                idx = len(seg["frames"]) + 1
                seg["frames"].append(
                    (idx, _real_queue(x, vid, lane_rows), _gate(x, vid, lane, lane_rows, edges[edge]))
                )
            elif seg is not None:
                segments.append(_close(seg, t, _real_queue(x, vid, lane_rows), dt))
                del open_seg[vid]
                pending[vid] = {"seg": seg, "left": POST_RELEASE_STEPS, "max": 0.0}

    for seg in open_seg.values():
        segments.append(_close(seg, None, None, dt))
    # 观察窗被数据结束截断的段：post_max 取已观测到的最大值（下界，不是完整的 5 步）
    for pend in pending.values():
        pend["seg"]["post_max"] = pend["max"]

    sustain = {k: sum(1 for s in segments if s["n"] >= k) for k in CUT_POINTS}
    dur_ge = {k: sum(1 for s in segments if s["dur"] + 1e-9 >= k * dt) for k in CUT_POINTS}
    real_queue: dict[int, tuple[int, int]] = {}
    gate: dict[int, tuple[int, int]] = {}
    for k in CUT_POINTS:
        tail = [f for s in segments if s["n"] >= k for f in s["frames"] if f[0] >= k]
        real_queue[k] = (sum(1 for f in tail if not f[1]), len(tail))
        gate[k] = (sum(1 for f in tail if f[2]), len(tail))

    straight = [s for s in segments if (s["edge"], s["lane"]) == STRAIGHT_LANE]
    rel = [s for s in straight if s["release_rq"] is not None]
    post = sorted(s["post_max"] for s in straight if s["post_max"] is not None)
    p50 = post[min(len(post) - 1, int(0.5 * len(post)))] if post else None

    return {
        "span_s": (times[0], times[-1]),
        "n_times": len(times),
        "dt": dt,
        "gap_splits": gap_splits,
        "segments": len(segments),
        "sustain": sustain,
        "dur_ge": dur_ge,
        "real_queue": real_queue,
        "gate": gate,
        "straight": {
            "n": len(straight),
            "release_rq": (sum(1 for s in rel if s["release_rq"]), len(rel)),
            "post_p50": p50,
            "n_ge10": sum(1 for s in straight if s["n"] >= 10),
        },
    }


def _pct(hit: int, total: int) -> str:
    """`hit/total` 的百分比文本；分母 0 时返回 `n/a`。"""
    return f"{100.0 * hit / total:.1f}%" if total else "n/a"


def _pct100(hit: int, total: int) -> float | None:
    """`hit/total` 的百分比数值；分母 0 时返回 `None`。"""
    return 100.0 * hit / total if total else None


def _verdict(pct: float | None, total: int) -> str:
    """Gate 0 三态结论（spec §5.1 / §5.2 预注册判据）。"""
    if pct is None or not total:
        return "无尾部帧 => 该规则对该生产者无可测绑定面"
    if pct >= 10.0:
        return ">=10% => T-50B 开工"
    if pct < 5.0:
        return "<5% => 本批收口、开关不落地（LS_* 保持 29）"
    return "5-10% => 交用户裁决"


def report(label: str, st: dict) -> None:
    """打印一个生产者的帧序归因报告与一行可复制判据行。"""
    sus, dur = st["sustain"], st["dur_ge"]
    dt = st["dt"]
    print(f"=== {label} ===")
    print(f"  span {st['span_s'][0]}..{st['span_s'][1]}  times={st['n_times']}  dt={dt}"
          f"  gap_splits={st['gap_splits']}")
    print(f"  stop segments {st['segments']}")
    print(f"  A1 口径自洽: frames >=10/15/20 = {sus[10]}/{sus[15]}/{sus[20]}"
          f"  vs  dur >={10 * dt:.1f}/{15 * dt:.1f}/{20 * dt:.1f}s = {dur[10]}/{dur[15]}/{dur[20]}"
          f"  => {'一致' if all(sus[k] == dur[k] for k in CUT_POINTS) else '不一致（口径作废）'}")
    print(f"  A1 字面式(>=10 帧 vs >=2 s): {sus[10]} vs {dur[20]}  差={abs(sus[10] - dur[20])}"
          f"  => {'成立' if abs(sus[10] - dur[20]) <= 1 else '不成立（该式等价于「不存在 10–19 帧段」）'}")
    print("  A2 not_real_queue 占比（H-A 判据）: " + "  ".join(
        f">={k}:{_pct(*st['real_queue'][k])}" for k in CUT_POINTS))
    print("  A2 real_queue 占比（对照）: " + "  ".join(
        f">={k}:{_pct(st['real_queue'][k][1] - st['real_queue'][k][0], st['real_queue'][k][1])}"
        f"(n={st['real_queue'][k][1]})" for k in CUT_POINTS))
    print("  Gate0 绑定率下界（离线下界，非精确）: " + "  ".join(
        f">={k}:{_pct(*st['gate'][k])}" for k in CUT_POINTS))
    s = st["straight"]
    p50 = "-" if s["post_p50"] is None else f"{s['post_p50']:.2f}"
    print(f"  H-B 直行车道 3-1: 段数={s['n']}（>=10 帧 {s['n_ge10']}）"
          f"  释放帧 real_queue={_pct(*s['release_rq'])}（n={s['release_rq'][1]}）"
          f"  释放后 5 步内 max speed p50={p50}")
    g_hit, g_tot = st["gate"][20]
    print(f"  gate_verdict(>=20): {_verdict(_pct100(g_hit, g_tot), g_tot)}")
    print(f"  [{label}] sustain={sus[10]}/{sus[15]}/{sus[20]}"
          f" real_queue={_pct(*st['real_queue'][10])}/{_pct(*st['real_queue'][15])}/{_pct(*st['real_queue'][20])}"
          f" gate={_pct(*st['gate'][10])}/{_pct(*st['gate'][15])}/{_pct(*st['gate'][20])}"
          f" straight31={s['n']}")


def _split_arg(arg: str) -> tuple[str, str]:
    """把 `path:label` 拆成 `(path, label)`；不像 label 时原样返回并给空 label。"""
    path, sep, label = arg.rpartition(":")
    if sep and path and label and not label.endswith(LABEL_SUFFIX_CHARS):
        return path, label
    return arg, ""


def main(argv: list[str] | None = None) -> int:
    """命令行入口；返回进程退出码（0 跑通 / 1 空轨迹 / 2 读不到文件）。"""
    ap = argparse.ArgumentParser(
        description="停驶尾巴的帧序归因探针（只读，两侧同口径）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    ap.add_argument("csvs", nargs="+", metavar="path[:label]",
                    help="轨迹 CSV，可多次传入；`path:label` 给该生产者打标签")
    args = ap.parse_args(argv)
    for arg in args.csvs:
        path, label = _split_arg(arg)
        label = label or os.path.basename(path)
        try:
            rows = load(path)
        except OSError as exc:
            print(f"{label}: 读不到 {path}: {exc}", file=sys.stderr)
            return 2
        st = analyse(rows)
        if "error" in st:
            print(f"{label}: {st['error']}", file=sys.stderr)
            return 1
        report(label, st)
    return 0


if __name__ == "__main__":
    sys.exit(main())
