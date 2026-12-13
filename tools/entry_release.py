#!/usr/bin/env python
"""入口放行探针：0.40 s 的 dwell 差落在哪一跳（TD-141 第一段，只读）。

问题
----
入口 dwell 我们 **2.40 s**、原版 **2.00 s**（批次 60）。读码已确认两条**源码事实**：
① 放行是**整秒制**（`sim.rs::activate_vehicles`，每秒一次 + 受阻 `deferred` 顺延，对应
`VehicleManagement.activateVehicle`）；② 入口占位半径 **15 m**（`SEEN_DISTANCE=10` + 半车长，
对应 `LaneDto.isAvailableDepartureForVehicle`）。`LS_ENTRY_GAP=0` 已试过无效（`sim.rs:160`）。
所以剩下的问题是：**那 0.40 s 落在「清空 15 m」这一跳，还是别处？**

预注册判据（spec = `.scratch/batch69-t69a/spec.md`）
--------------------------------------------------
    H1 量化闭合：同车道相邻投放间隔 Δ == ceil(t_clear15)，占比 ≥ 0.80
    H2 差在清空：t_clear15 p50 原版 ≤ 2.0 s 且我们 ≥ 2.2 s
    H3 下一跳  ：首样本速度差 ≥ 1 m/s ⇒ 初速/hold；否则指向入口跟驰余量

字段定义
--------
    t_clear15   本车在 edge1 首个样本 → 首次 `pos ≥ 15` 的线性插值时刻之差（秒）
    Δ           同一 `(edge, lane)` 内相邻两次首现的间隔（秒）
    缺口        当 Δ > ceil(t_clear15)（多等了一整秒）时，**应放行那一秒**该车道头车距 15 m 的差额（米）

**行口径（批次 72 / T-72A 订正）**：`is_transfer=1` 的行一律剔除——原版连接器样本的 `position`
是**连接器进度**（不是 edge 上的位置），且该车已从车道车辆表移除（`UpdateVehicleLocation:215-232`）。
混进来会把「已驶离本段、正在过节点」的车当成「紧贴入口的前车」，伪造 `gap < 0`
（批次 70/71 的 953 条全是这类）。本实现连接器样本记下游 edge + 负 `pos`，本就被挡住。

用法
----
    python tools/entry_release.py --col ORIG=runs/orig_sock_highM/traj.csv \
        --col Z5G5=runs/b37_stopped_hold.csv
    python tools/entry_release.py --col Z5G5=runs/b37_stopped_hold.csv --pin 1_2_1,12
    python tools/entry_release.py --self-test

退出码：`0` 正常 / `1` 空轨迹、读不到或自检失败 / `3` 表头缺位置列（`pos`/`position` 都没有）。
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

import flow_compare as fc
import conn_stop_onset as onset

__all__ = ["SpawnEvent", "ColStats", "events_of", "judge"]

# ---- 预注册常量（改这里等于改预注册）----------------------------------------
ENTRY_EDGE = 1  # 投放路段（主线=edge1）
CLEAR_POS = 15.0  # 占位半径：SEEN_DISTANCE(10) + 半车长(5)
H1_SHARE = 0.80  # Δ == ceil(t_clear15) 的占比下限
H2_ORIG_MAX = 2.0  # 原版 t_clear15 p50 上限
H2_OURS_MIN = 2.2  # 我们 t_clear15 p50 下限
H3_SPEED_GAP = 1.0  # 首速差阈值（m/s）
MIN_EVENTS = 100  # 少于该数只报方向


class SpawnEvent:
    """一次 edge1 投放：首现时刻、首速、清空 15 m 的时刻。"""

    __slots__ = ("vid", "lane", "t0", "speed0", "t_clear", "pos_at_1s", "speed_at_1s", "leader_gap", "p0",
                 "leader_vid")

    def __init__(self, vid: str, lane: int, t0: float, speed0: float) -> None:
        self.vid = vid
        self.lane = lane
        self.t0 = t0
        self.speed0 = speed0
        self.t_clear: float | None = None
        self.pos_at_1s: float | None = None  # t0+1 s 时的位置（看「首秒走了多远」）
        self.speed_at_1s: float | None = None
        # 投放帧同车道前车距（`gap = 领先车 pos − 本车 pos − 半车长之和`）；无前车 = None
        self.leader_gap: float | None = None
        # 首样本的位置：≈0 表示「首样本就是投放帧」；明显 >0 说明轨迹采样晚于投放（口径陷阱）
        self.p0 = 0.0
        # 投放帧那条「前车」的身份（用于判它是不是同帧刚换道进来的车）
        self.leader_vid: str | None = None

    @property
    def clear_time(self) -> float | None:
        return None if self.t_clear is None else self.t_clear - self.t0


class ColStats:
    def __init__(self, label: str, orig: bool) -> None:
        self.label = label
        self.orig = orig
        self.events: list[SpawnEvent] = []
        self.deltas: list[float] = []
        self.residuals: list[int] = []  # Δ − ceil(t_clear15)
        self.shortfalls: list[float] = []  # 多等一秒时头车差多少到 15 m
        self.first_speeds: list[float] = []
        self.clear_times: list[float] = []
        self.pos_at_1s: list[float] = []
        self.accels: list[float] = []

    def q(self, vals: list[float], p: float) -> float | None:
        if not vals:
            return None
        s = sorted(vals)
        return s[min(len(s) - 1, int(len(s) * p))]

    def add(self, ev: SpawnEvent) -> None:
        self.events.append(ev)
        ct = ev.clear_time
        if ct is not None:
            self.clear_times.append(ct)
            if ev.pos_at_1s is not None:
                # 0→15 m 段的平均加速度（用首秒位移先验，再按总时长校正）
                self.pos_at_1s.append(ev.pos_at_1s)
                self.accels.append(2.0 * CLEAR_POS / (ct * ct) if ct > 0 else 0.0)
        if ev.speed0 is not None:
            self.first_speeds.append(ev.speed0)


def events_of(rows, orig: bool, entry_edge: int = ENTRY_EDGE) -> list[SpawnEvent]:
    """把轨迹切成「edge1 上的投放事件」。

    行元组：`(t, vid, x, y, speed, lane, edge, pos, position, is_transfer)`（`flow_compare.load(extra_cols)`）。
    两侧位置列不同名：本实现 `pos`（沿车道米）、原版 `position`（**正进度**）。

    **必须剔除 `is_transfer=1` 的行**（批次 72 / T-72A 实测）：原版车进连接器时
    `setTransfer(true)` + `travelPos=0` + 从 `laneVehicleNum` 移除，而 `edge/lane` 仍记**上游**
    （`UpdateVehicleLocation.java:215-232`）⇒ 这些行的 `position` 是**连接器进度**（0…~30 m），
    既不是 edge 上的位置，也不在车道车辆表里。混进来会把「已驶离本段、正在通过节点」的车
    当成「紧贴入口的前车」，伪造出 `gap < 0` 的紧前车（批次 70/71 的 953 条全是这类）。
    本实现的连接器样本记下游 edge + 负 `pos`，本就被 `pos <= p0` 挡住；两侧同口径靠这一行。
    """
    by_vid: dict[str, list[tuple[float, int, float, float]]] = defaultdict(list)
    frame_lane: dict[tuple[float, int], list[tuple[float, str]]] = defaultdict(list)
    for r in rows:
        t, vid, _x, _y, sp, lane, edge = r[:7]
        pos = r[7] if len(r) > 7 and r[7] is not None else (r[8] if len(r) > 8 else None)
        tr = r[9] if len(r) > 9 and r[9] is not None else 0.0
        if edge != entry_edge or lane is None or pos is None or tr:
            continue
        by_vid[vid].append((t, lane, float(pos), sp if sp is not None else 0.0))
        frame_lane[(round(t, 1), lane)].append((float(pos), vid))

    out: list[SpawnEvent] = []
    for vid, samples in by_vid.items():
        samples.sort()
        t0, lane, p0, sp0 = samples[0]
        ev = SpawnEvent(vid, lane, round(t0, 3), sp0)
        ev.p0 = round(p0, 3)
        for (t, _ln, pos, sp) in samples:
            if pos >= CLEAR_POS:
                ev.t_clear = round(t, 3)
                break
        for (t, _ln, pos, sp) in samples:
            if t >= t0 + 1.0 - 1e-9:
                ev.pos_at_1s = pos
                ev.speed_at_1s = sp
                break
        # 投放帧同车道前车（`pos` 更大的最近者）⇒ 前车距
        best: float | None = None
        best_vid: str | None = None
        for (pos, other) in frame_lane.get((round(t0, 1), lane), []):
            if other == vid or pos <= p0:
                continue
            if best is None or pos < best:
                best = pos
                best_vid = other
        if best is not None:
            ev.leader_gap = round((best - p0) - 5.0, 2)  # 半车长之和 = (5+5)/2
            ev.leader_vid = best_vid
        out.append(ev)
    out.sort(key=lambda e: (e.lane, e.t0))
    return out


def fill_deltas(st: ColStats) -> None:
    """同车道相邻投放：Δ、残差（Δ − ceil(t_clear15)）、多等时的缺口。"""
    by_lane: dict[int, list[SpawnEvent]] = defaultdict(list)
    for ev in st.events:
        by_lane[ev.lane].append(ev)
    for lane_events in by_lane.values():
        lane_events.sort(key=lambda e: e.t0)
        for prev, nxt in zip(lane_events, lane_events[1:]):
            delta = round(nxt.t0 - prev.t0, 3)
            st.deltas.append(delta)
            ct = prev.clear_time
            if ct is None:
                continue
            pred = int(math.ceil(ct - 1e-9))
            st.residuals.append(int(round(delta)) - pred)
            if int(round(delta)) > pred:
                # 多等了一整秒：应放行那一秒（prev.t0 + pred）时头车还差多少到 15 m
                due = prev.t0 + pred
                short = CLEAR_POS - (prev.pos_at_1s if prev.pos_at_1s is not None else 0.0)
                st.shortfalls.append(round(short, 2) if short > 0 else 0.0)
                _ = due


def judge(st: ColStats, base: ColStats) -> tuple[str, dict]:
    """H1/H2/H3 预注册判定。"""
    share = None
    if st.residuals:
        share = sum(1 for r in st.residuals if r == 0) / len(st.residuals)
    share_base = None
    if base.residuals:
        share_base = sum(1 for r in base.residuals if r == 0) / len(base.residuals)
    ct_ours = st.q(st.clear_times, 0.5)
    ct_orig = base.q(base.clear_times, 0.5)
    sp_ours = st.q(st.first_speeds, 0.5)
    sp_orig = base.q(base.first_speeds, 0.5)
    d = {
        "H1_share": share,
        "H1_share_base": share_base,
        "ct_ours": ct_ours,
        "ct_orig": ct_orig,
        "sp_ours": sp_ours,
        "sp_orig": sp_orig,
        "n_ours": len(st.residuals),
        "n_base": len(base.residuals),
    }
    if len(st.residuals) < MIN_EVENTS or len(base.residuals) < MIN_EVENTS:
        return "样本不足（只报方向）", d
    if share is None or share < H1_SHARE:
        return "H1-不成立", d
    h2 = (ct_orig is not None and ct_ours is not None
          and ct_orig <= H2_ORIG_MAX and ct_ours >= H2_OURS_MIN)
    if not h2:
        return "H1-成立 ∧ H2-不成立", d
    if sp_ours is not None and sp_orig is not None and abs(sp_ours - sp_orig) >= H3_SPEED_GAP:
        return "H1 ∧ H2 成立 ⇒ 定位到「清空慢」，下一跳 = 首速（投放初速/保持步数）", d
    return "H1 ∧ H2 成立 ⇒ 定位到「清空慢」，下一跳 = 入口跟驰（余量/首车让行）", d


def print_st(st: ColStats) -> None:
    def f(x, w: int = 6, p: int = 2) -> str:
        return "  n/a " if x is None else f"{x:{w}.{p}f}"

    print(f"=== {st.label} ({'ORIG' if st.orig else 'ours'}) ===  edge1 投放事件 = {len(st.events)}"
          f"（有 Δ 的配对 = {len(st.deltas)}）")
    iv = st.deltas
    if iv:
        print(f"  投放间隔 Δ p10/p50/p90 = {f(st.q(iv, 0.1), 5, 1)}/{f(st.q(iv, 0.5), 5, 1)}/"
              f"{f(st.q(iv, 0.9), 5, 1)} s   占比 2 s = {100.0 * sum(1 for x in iv if round(x) == 2) / len(iv):.1f}%"
              f"  3 s = {100.0 * sum(1 for x in iv if round(x) == 3) / len(iv):.1f}%"
              f"  4 s = {100.0 * sum(1 for x in iv if round(x) == 4) / len(iv):.1f}%")
    print(f"  t_clear15（首现→pos≥15）p10/p50/p90 = {f(st.q(st.clear_times, 0.1))}/{f(st.q(st.clear_times, 0.5))}/"
          f"{f(st.q(st.clear_times, 0.9))} s（n={len(st.clear_times)}）")
    print(f"  首样本速度 p50 = {f(st.q(st.first_speeds, 0.5))} m/s   首秒位移 p50 = {f(st.q(st.pos_at_1s, 0.5))} m"
          f"   0→15 m 平均加速度 p50 = {f(st.q(st.accels, 0.5))} m/s²")
    if st.residuals:
        share = sum(1 for r in st.residuals if r == 0) / len(st.residuals)
        over = [r for r in st.residuals if r > 0]
        print(f"  H1 闭合：Δ == ceil(t_clear15) 占比 = {f(share, 6, 3)}（n={len(st.residuals)}）"
              f"   多等一秒 {len(over)} 次，差多少到 15 m p50 = {f(st.q(st.shortfalls, 0.5))} m")


#: 首速分桶的边界（前车距，米）；`None` 表示「无前车」
BUCKETS: tuple[tuple[str, float | None, float | None], ...] = (
    ("无前车", None, None),
    ("gap<0", -1e9, 0.0),
    ("0–5", 0.0, 5.0),
    ("5–10", 5.0, 10.0),
    ("10–15", 10.0, 15.0),
    ("≥15", 15.0, 1e9),
)
SPEED_GAP_A = 0.5  # 同桶首速差阈值（m/s）
MIN_BUCKET = 30  # 每桶两侧最少事件数


def bucket_of(gap: float | None) -> str:
    if gap is None:
        return "无前车"
    for name, lo, hi in BUCKETS:
        if lo is None:
            continue
        if lo <= gap < hi:
            return name
    return "≥15"


def bucket_stats(st: ColStats, p0_max: float | None = None) -> dict[str, dict]:
    """每个前车距桶：事件数、首速 p50、t_clear15 p50。

    `p0_max` = 只保留「首样本位置 < p0_max」的事件（用于剔除「轨迹采样晚于投放」的污染）。
    """
    out: dict[str, dict] = {}
    for name, _lo, _hi in BUCKETS:
        evs = [e for e in st.events
               if bucket_of(e.leader_gap) == name and (p0_max is None or e.p0 < p0_max)]
        speeds = [e.speed0 for e in evs]
        clears = [e.clear_time for e in evs if e.clear_time is not None]
        out[name] = {
            "n": len(evs),
            "speed": st.q(speeds, 0.5),
            "clear": st.q(clears, 0.5),
        }
    return out


def sampling_share(st: ColStats, p0_max: float = 1.0) -> float | None:
    """首样本位置 < `p0_max` 的事件占比 —— 「首样本是否就是投放帧」的指示量。"""
    if not st.events:
        return None
    return sum(1 for e in st.events if e.p0 < p0_max) / len(st.events)


def judge_buckets(st: ColStats, base: ColStats, p0_max: float | None = None) -> tuple[str, dict]:
    """H-a1 / H-a2：同一前车距下我们是不是就已经更慢。"""
    ours, orig = bucket_stats(st, p0_max), bucket_stats(base, p0_max)
    rows = []
    for name, _lo, _hi in BUCKETS:
        a, b = ours[name], orig[name]
        if a["n"] < MIN_BUCKET or b["n"] < MIN_BUCKET:
            continue
        diff = None
        if a["speed"] is not None and b["speed"] is not None:
            diff = round(a["speed"] - b["speed"], 2)
        rows.append({"bucket": name, "n_ours": a["n"], "n_orig": b["n"],
                     "speed_ours": a["speed"], "speed_orig": b["speed"], "diff": diff,
                     "clear_ours": a["clear"], "clear_orig": b["clear"]})
    slow = [r for r in rows if r["diff"] is not None and r["diff"] <= -SPEED_GAP_A]
    detail = {"rows": rows, "n_valid": len(rows), "n_slow": len(slow)}
    if len(rows) < 2:
        return "样本不足（有效桶 <2，只报方向）", detail
    if len(slow) >= min(3, len(rows)):
        return "H-a1 成立 ⇒ 差在投放初速/保持步数（同前车距下我们就更慢）", detail
    if not slow:
        return "H-a2 成立 ⇒ 首速不是差异，差异在投放后第一秒的入场跟驰", detail
    return f"混合 ⇒ 主因桶 {','.join(r['bucket'] for r in slow)}（并因：其余桶近似）", detail


def print_buckets(st: ColStats, p0_max: float | None = None) -> None:
    def f(x, w: int = 6, p: int = 2) -> str:
        return "  n/a " if x is None else f"{x:{w}.{p}f}"

    bs = bucket_stats(st, p0_max)
    share = sampling_share(st)
    tag = "" if p0_max is None else f"（只取首样本位置 <{p0_max:g} m）"
    print(f"  首速按前车距分桶{tag}（{st.label}）："
          f"首样本位置 <1 m 的事件占比 = {'n/a' if share is None else f'{100.0 * share:.1f}%'}")
    print(f"    {'桶':>8s} {'n':>6s} {'首速 p50':>9s} {'t_clear15 p50':>14s}")
    for name, _lo, _hi in BUCKETS:
        b = bs[name]
        if not b["n"]:
            continue
        print(f"    {name:>8s} {b['n']:>6d} {f(b['speed'], 9)} {f(b['clear'], 14)}")


def print_pin(pin: str, tracks: dict) -> int:
    vid, _, ts = pin.partition(",")
    tr = tracks.get(vid)
    if tr is None:
        print(f"  [pin] 轨迹里没有车辆 {vid}", file=sys.stderr)
        return 1
    j = onset._index_at(tr, round(float(ts), 3), 0.05)
    if j is None:
        print(f"  [pin] 车辆 {vid} 在该时刻没有样本", file=sys.stderr)
        return 1
    print(f"  [pin] {vid} t={tr.t[j]:.1f} edge={tr.edge[j]} lane={tr.lane[j]} pos={tr.p[j]:.3f} "
          f"speed={tr.speed[j]:.3f}（占位判据：pos < {CLEAR_POS} 即「挡住入口」）")
    return 0


def _self_test() -> int:
    """机械自检：连接器（`is_transfer=1`）样本**不得**被当成同车道前车。

    合成三帧（行形状 = `fc.load(extra_cols=("pos","position","is_transfer"))` 的 10 元组）：
      ① t=5 lane1：`L` 已在连接器（`is_transfer=1, position=3.0`）+ 新车 `N`（p0=3.0）
         ⇒ `N.leader_gap is None`（这就是批次 70/71 的 953 条假紧前车）
      ② t=7 lane2：真同车道前车 `R`（pos=18.0）+ `N2`（p0=3.0）⇒ gap = 18−3−5 = 10.0
      ③ t=9 lane2：真同车道前车 `T`（pos=16.0）+ `N3`（p0=3.0）⇒ gap = 8.0（紧前车仍须被看见）
    """
    def row(t: float, vid: str, lane: int, pos: float, tr: float) -> tuple:
        return (t, vid, 0.0, 0.0, 5.0, lane, ENTRY_EDGE, None, pos, tr) if tr else \
            (t, vid, 0.0, 0.0, 5.0, lane, ENTRY_EDGE, pos, None, 0.0)

    rows = [
        row(0.0, "L", 1, 0.0, 0.0), row(5.0, "L", 1, 3.76, 1.0),
        row(5.0, "N", 1, 3.0, 0.0),
        row(7.0, "R", 2, 18.0, 0.0), row(7.0, "N2", 2, 3.0, 0.0),
        row(9.0, "T", 2, 16.0, 0.0), row(9.0, "N3", 2, 3.0, 0.0),
    ]
    ev = {e.vid: e for e in events_of(rows, orig=True)}
    cases = [
        ("转录车不当前车（3.76 m 的连接器车）", ev["N"].leader_gap, None),
        ("真前车 18 m", ev["N2"].leader_gap, 10.0),
        ("真紧前车 16 m", ev["N3"].leader_gap, 8.0),
        ("转录车本身仍是投放事件", ev["L"].leader_gap, None),
    ]
    bad = [(name, got, want) for name, got, want in cases if got != want]
    for name, got, want in cases:
        print(f"  [{'ok' if got == want else 'FAIL'}] {name}: 实测 {got!r} / 期望 {want!r}")
    if bad:
        print(f"[FAIL] 自检失败 {len(bad)}/{len(cases)}", file=sys.stderr)
        return 1
    print(f"[ok] 自检通过 {len(cases)}/{len(cases)}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="入口放行探针（T-69A）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--col", action="append", default=[], metavar="LABEL=CSV")
    ap.add_argument("--pin", default=None, help="单点：vid,t（配合单列）")
    ap.add_argument("--buckets", action="store_true",
                    help="额外按「投放帧前车距」分桶出首速曲线（H-a1/H-a2，T-70A）")
    ap.add_argument("--buckets-strict", action="store_true",
                    help="分桶只取「首样本位置 <1 m」的事件（剔除轨迹采样晚于投放的污染）")
    ap.add_argument("--self-test", action="store_true",
                    help="机械自检：连接器样本不得当前车（T-72A）")
    args = ap.parse_args(argv)
    if args.self_test:
        return _self_test()
    if not args.col:
        ap.error("至少给一个 --col LABEL=CSV")
    p0_max = 1.0 if args.buckets_strict else None

    cols: list[ColStats] = []
    for spec in args.col:
        label, _, path = spec.partition("=")
        try:
            rows = fc.load(path, extra_cols=("pos", "position", "is_transfer"))
        except OSError as exc:
            print(f"{label}: 读不到 {path}（{exc}）", file=sys.stderr)
            return 1
        if not rows:
            print(f"{label}: 轨迹为空")
            return 1
        has_pos = any(len(r) > 7 and (r[7] is not None or (len(r) > 8 and r[8] is not None)) for r in rows[:5000])
        if not has_pos:
            print(f"{label}: 表头既无 pos 也无 position ⇒ 无法判占位", file=sys.stderr)
            return 3
        orig = "position" in open(path, encoding="utf-8", errors="replace").readline()
        st = ColStats(label, orig)
        for ev in events_of(rows, orig):
            st.add(ev)
        fill_deltas(st)
        print_st(st)
        if args.buckets:
            print_buckets(st, p0_max)
        if args.pin:
            tracks, _meta, _dt = onset.read_all(path)
            return print_pin(args.pin, tracks)
        cols.append(st)

    if len(cols) < 2:
        return 0
    base = next((c for c in cols if c.orig), cols[0])
    for st in cols:
        if st is base:
            continue
        tag, d = judge(st, base)
        print(f"\n--- {st.label} vs {base.label} ---")
        print(f"    H1 闭合率   我们 = {d['H1_share']}   ORIG = {d['H1_share_base']}（阈值 ≥{H1_SHARE}）")
        print(f"    t_clear15 p50 我们 = {d['ct_ours']}   ORIG = {d['ct_orig']}"
              f"（H2：ORIG ≤{H2_ORIG_MAX} ∧ 我们 ≥{H2_OURS_MIN}）")
        print(f"    首样本速度 p50 我们 = {d['sp_ours']}   ORIG = {d['sp_orig']}（H3 阈 {H3_SPEED_GAP} m/s）")
        print(f"    ⇒ **{tag}**")
        if args.buckets:
            btag, bd = judge_buckets(st, base, p0_max)
            print(f"    分桶（前车距）：有效桶 {bd['n_valid']} 个，其中同桶更慢 ≥{SPEED_GAP_A} m/s 的 "
                  f"{bd['n_slow']} 个")
            for r in bd["rows"]:
                print(f"      {r['bucket']:>7s} n={r['n_ours']}/{r['n_orig']:<5d} "
                      f"首速 我们={r['speed_ours']} ORIG={r['speed_orig']} Δ={r['diff']}  "
                      f"t_clear15 我们={r['clear_ours']} ORIG={r['clear_orig']}")
            print(f"    ⇒ **{btag}**")
    return 0


if __name__ == "__main__":
    sys.exit(main())
