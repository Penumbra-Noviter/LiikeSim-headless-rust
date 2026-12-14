#!/usr/bin/env python
"""节点 2（edge3 三车道 → edge4 两车道）放行节拍时间轴 + 0.2 s 差额分解（T-76A，只读）。

要回答的问题
------------
批次 75 的权威实测是「节点 2 跨车道配对放行间隔 p50 = 原版 1.00 s、本实现 1.20 s」
（`DEV_LOG.md`〈批次 75〉§75 子代理表；容量 1.00 → 0.83 veh/s）。轨迹只能证明「进出间隔
守恒」，不能区分 0.2 s 来自 ① 准入晚 2 帧 ② 离场晚 2 帧 ③ 计时器/事件起点不同。

**批次 76 的结论（`DEV_LOG.md`〈批次 76〉）**：0.2 s 只在「节点三条进口车道的到达间隔」
口径出现，且属**改前默认**（T-75A 后当前默认已降到 1.10 s、mean 差 0.15 s）；只取两条
合流连接器时两侧 p50 都是 1.9–2.0 s（被需求空档主导），**不是合流放行槽**。原版源码
无准入闸、无整秒计时器（进连接器是纯位移事件，`VehicleFollower.zipperMergeVehicles`
只做合并轴 Krauss 跟驰）。残差归上游等待/管线深度，见本工具的三段分解。

本工具把**一次穿越（episode）**拆成时间轴上的五个时刻，并在**两种锚点**上做三段分解：

    t_last_on_edge3 ─> t_d30 ─> t_enter ─> t_release ─> t_exit
                       （D=30 m）  （进连接器）  （首次 speed≥0.1）  （下游路段首样本）

* `D` = 到**合流点（连接器末端）**的剩余距离；`t_d30` = 首个 `D ≤ conn_len + 30` 的样本，
  即**进口车道最后 30 m 的入口**。这个锚点是**相位中立**的：本实现把等待记在进口带
  （edge3 最后 30 m，`ZIP_APPROACH_ZONE = 30`）、原版记在连接器内
  （`CODE_WIKI.md` §8.3 + 本文件 §源码事实），只有以几何点为准才能比。
  注：`D ≤ 30` 在进口车道上不可达（`D ≥ conn_len ≈ 30.07`），故锚点取 `conn_len + 30`。
* `t_release` = 停驶段之后**首个 speed ≥ 0.1** 的帧；全程不停驶的车 = 进场帧本身。

两种配对口径（`--metric`）
-------------------------
* `merge`：只取两条**合流**连接器 (3,2)->(4,2) / (3,3)->(4,2)。
* `node` ：节点 2 的**全部三条**进口连接器 (3,1)->(4,1) / (3,2)->(4,2) / (3,3)->(4,2)。
  **权威数字 1.00 vs 1.20（以及当前默认的 1.10）只在这一口径下复现**——见 §实测的
  "到达口径复现"。`merge` 口径的 p50 在两侧都是 1.9–2.0 s，被需求空档主导，**不是**放行槽。

配对 = 按 `t_enter` 排序后相邻两次穿越，按进口车道是否相同标 `cross` / `same`。

三段分解（逐对**恒等式**，闭合差恒为 0；跨列差额用 mean 口径才可加）
--------------------------------------------------------------------
进场锚（闭合 Δ_enter = t_enter(next) − t_enter(prev)，全部量属于 prev）：

    Δ_enter = admit + dwell_pre + dwell_post
    admit      = t_enter(next) − t_exit(prev)     # 准入延迟（相对前车**离开**）
    dwell_pre  = t_release(prev) − t_enter(prev)  # 前车连接器内停留（进 → 放行）
    dwell_post = t_exit(prev) − t_release(prev)   # 离场后节拍（放行 → 离开）

离场锚（闭合 Δ_exit = t_exit(next) − t_exit(prev)，全部量属于 next；**权威口径**）：

    Δ_exit = admit_n + dwell_pre_n + dwell_post_n
    admit_n      = t_enter(next) − t_exit(prev)
    dwell_pre_n  = t_release(next) − t_enter(next)
    dwell_post_n = t_exit(next) − t_release(next) = tail

D=30 m 锚（同样闭合 Δ_exit，但**不含相位约定**，两侧可比）：

    Δ_exit = reach_lag + wait_zone + tail
    reach_lag = t_d30(next)  − t_exit(prev)   # 后车进入末 30 m 相对前车离开的滞后（到达节拍）
    wait_zone = t_release(next) − t_d30(next)  # 末 30 m 内的等待（放行规则）
    tail      = t_exit(next)  − t_release(next) # 放行后到合流点的行程（运动学）

饱和子集：`t_d30(next) ≤ t_exit(prev)`（后车在前车离开时**已在**末 30 m 内）⇒ 该间隔由
节点服务节拍决定，不是需求空档。两组都报，避免把「车少 ⇒ 间隔长」读成「放行慢」。

口径（两侧各自判相位 —— `CODE_WIKI.md` §8.2 / §8.3，勿混用）
-----------------------------------------------------------
* 本实现 `pos < 0` 为连接器相位、`edge` 记**下游** edge；`from_edge/lane` 取上一个路段样本。
* 原版 `is_transfer == 1` 为连接器相位、保留**上游** `edge/lane`、`position` = 连接器正进度。
* 时刻一律先吸附到帧号 `round(t/dt)` 再换秒（原版 `sim_time` ±1e-4 抖动，批次 62 §62.1）。

Usage
-----
    python tools/conn_timeline.py \
        --col ORIG=runs/orig_sock_highM/traj.csv \
        --col B75=runs/b75_new_g1_r1.csv \
        --col AP0=runs/b62_ap0.csv
    python tools/conn_timeline.py --col B75=runs/b75_new_g1_r1.csv \
        --metric merge --pin 5_1200_1

退出码：`0` 正常 / `1` 空轨迹或读不到 / `3` 表头不合格。只读（只有给了 `--out-dir` 才写盘）。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

__all__ = ["Episode", "Pair", "episodes_of", "pair_up", "decompose"]

# ---- 复用既有只读工具（`tools/conn_stop_onset.py` 的读取器 / 几何口径 / 连接器表）----
_REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_REPO / "tools"))
import conn_stop_onset as onset  # noqa: E402

DT = onset.DT
V_HALT = onset.V_HALT                  # 0.1 m/s：停驶判据（同 flow_compare / stop_dwell / 批次 61）
MERGE_KEYS = ((3, 2), (3, 3))          # 合流到 (4,2) 的两条
NODE_KEYS = ((3, 1), (3, 2), (3, 3))   # 节点 2 的全部三条进口连接器
D_ANCHOR = 30.0                        # 相位中立锚点：到合流点（连接器末端）剩余 30 m
HIST_HI = 4.0
HIST_STEP = 0.1
Q = (0.1, 0.5, 0.9)


@dataclass
class Episode:
    """一次连接器穿越（同车、同连接器、时间连续）。时间一律以帧号存。"""

    vid: str
    key: tuple[int, int]        # (from_edge, from_lane)
    lane: int
    f_last3: int | None         # 最后一条进口路段样本
    f_d30: int | None           # 首个 D ≤ 30 m 的样本（进口路段或连接器）
    f_enter: int                # 第一条连接器样本
    f_release: int              # 停驶段后首个 speed ≥ V_HALT 的帧（不停驶 = f_enter）
    f_exit: int                 # 第一条下游 edge 的非连接器样本
    f_last_conn: int            # 最后一条连接器样本
    pos0: float                 # 进场帧连接器进度（0 → conn_len，朝合流点）
    pos_stop: float | None      # 停驶首帧进度
    pos_release: float | None   # 放行帧进度
    pos_d30: float | None       # D=30 m 锚点处的连接器进度（在路段上则为 None）
    halted: bool
    n_conn_frames: int
    stop_frames: int
    seconds: list[float] = field(default_factory=list)   # 连接器内每帧 t（相对进场）
    progress: list[float] = field(default_factory=list)
    speeds: list[float] = field(default_factory=list)

    # ---- 派生量（秒；整帧量化）------------------------------------------
    @property
    def t_last3(self) -> float:
        return _sec(self.f_last3) if self.f_last3 is not None else float("nan")

    @property
    def t_d30(self) -> float:
        return _sec(self.f_d30) if self.f_d30 is not None else float("nan")

    @property
    def t_enter(self) -> float:
        return _sec(self.f_enter)

    @property
    def t_release(self) -> float:
        return _sec(self.f_release)

    @property
    def t_exit(self) -> float:
        return _sec(self.f_exit)

    @property
    def dwell(self) -> float:
        return _sec(self.f_exit - self.f_enter)

    @property
    def entry_lag(self) -> float:
        """t_enter − t_last_edge3：应恒为 0.1 s（采样跨步校验）。"""
        return _sec(self.f_enter - self.f_last3) if self.f_last3 is not None else float("nan")

    @property
    def exit_lag(self) -> float:
        """t_exit − 末条连接器样本：应恒为 0.1 s。"""
        return _sec(self.f_exit - self.f_last_conn)


def _sec(frames: int | float) -> float:
    return round(frames * DT, 6)


def _frame(t: float) -> int:
    return int(round(t / DT))


def episodes_of(tracks: dict, orig: bool, clen: dict, road_len: dict,
                keys: tuple[tuple[int, int], ...]) -> list[Episode]:
    """切出 `keys` 里各连接器的全部穿越 episode，按 (t_enter, lane, vid) 排序。"""
    out: list[Episode] = []
    for vid, tr in tracks.items():
        n = len(tr.t)
        j = 0
        while j < n:
            key = (tr.fedge[j], tr.flane[j]) if tr.conn[j] else None
            if key not in keys:
                j += 1
                continue
            k = j
            while k + 1 < n and tr.conn[k + 1] and (tr.fedge[k + 1], tr.flane[k + 1]) == key:
                k += 1
            to_edge, to_lane = onset.CONNECTORS[key]
            klen = onset.conn_len_of(clen, key)

            # 最后一条进口路段样本（紧邻进场帧之前）
            f_last3 = None
            q = j - 1
            if 0 <= q < n and not tr.conn[q] and tr.edge[q] == key[0] and tr.lane[q] == key[1]:
                f_last3 = _frame(tr.t[q])

            # D 锚点 = 进口车道**最后 30 m 的入口**（到合流点 D ≤ conn_len + 30）：
            # 这是纯几何点（不依赖「等待记在车道还是连接器」的相位约定），两侧可比；
            # 也正是本实现 `ZIP_APPROACH_ZONE = 30` 的作用区入口。
            # 取**最早**一条满足 D ≤ 阈值的样本（要往上游走穿整个区，不能只看紧邻那一条）。
            f_d30 = _frame(tr.t[j]) if klen <= D_ANCHOR else None
            pos_d30 = None
            q = j - 1
            first_q = None
            while q >= 0 and not tr.conn[q] and tr.edge[q] == key[0] and tr.lane[q] == key[1]:
                d = onset.dist_to_merge(tr, q, orig, clen, road_len, to_edge, to_lane)
                if d > klen + D_ANCHOR:
                    break
                first_q = q
                q -= 1
            if first_q is not None:
                f_d30 = _frame(tr.t[first_q])
            if f_d30 == _frame(tr.t[j]):
                pos_d30 = (klen - tr.p[j]) if orig else (-tr.p[j])

            # 下游路段首样本（= 离场）
            f_exit = None
            q = k + 1
            while q < n and tr.conn[q] and (tr.fedge[q], tr.flane[q]) == key:
                q += 1
            if q < n and tr.edge[q] == to_edge and tr.p[q] >= 0.0:
                f_exit = _frame(tr.t[q])
            if f_exit is None:
                f_exit = _frame(tr.t[k]) + 1   # 文件截断 / 相位异常

            # 放行帧
            f_rel = _frame(tr.t[j])
            stop_frames = 0
            seen_stop = False
            for q in range(j, k + 1):
                sp = tr.speed[q]
                if sp < V_HALT:
                    seen_stop = True
                    stop_frames += 1
                elif seen_stop:
                    f_rel = _frame(tr.t[q])
                    break
            else:
                if seen_stop:
                    f_rel = f_exit

            prog = [(klen - tr.p[q]) if orig else (-tr.p[q]) for q in range(j, k + 1)]
            ep = Episode(
                vid=vid, key=key, lane=key[1], f_last3=f_last3, f_d30=f_d30,
                f_enter=_frame(tr.t[j]), f_release=f_rel, f_exit=f_exit,
                f_last_conn=_frame(tr.t[k]), pos0=prog[0], pos_stop=None,
                pos_release=None, pos_d30=pos_d30, halted=seen_stop,
                n_conn_frames=k - j + 1, stop_frames=stop_frames,
                seconds=[_sec(_frame(tr.t[q]) - _frame(tr.t[j])) for q in range(j, k + 1)],
                progress=prog, speeds=[tr.speed[q] for q in range(j, k + 1)],
            )
            for idx2, q in enumerate(range(j, k + 1)):
                if ep.pos_stop is None and tr.speed[q] < V_HALT:
                    ep.pos_stop = prog[idx2]
                if _frame(tr.t[q]) == f_rel:
                    ep.pos_release = prog[idx2]
                    break
            if ep.pos_release is None:
                ep.pos_release = prog[-1]
            out.append(ep)
            j = k + 1
    out.sort(key=lambda e: (e.f_enter, e.lane, e.vid))
    return out


@dataclass
class Pair:
    prev: Episode
    nxt: Episode
    kind: str  # "cross" | "same"


def pair_up(eps: list[Episode], t_min: float = 0.0) -> list[Pair]:
    """按**离场（放行）顺序**配对：相邻两次穿越，按进口车道是否相同标 cross / same。

    按 `t_exit` 而不是 `t_enter` 排序：权威口径「放行间隔」数的是**在合流点/edge4 起点
    出现的先后**（批次 75 子代理的到达口径），按进场排序会改变相邻关系。
    """
    seq = [e for e in eps if e.t_exit >= t_min]
    seq.sort(key=lambda e: (e.f_exit, e.lane, e.vid))
    return [Pair(a, b, "cross" if a.lane != b.lane else "same") for a, b in zip(seq, seq[1:])]


def decompose(p: Pair) -> dict:
    """一对的原始量与三段分解（三条逐对恒等式，闭合差恒 0）。"""
    a, b = p.prev, p.nxt
    f_enter, f_exit = b.f_enter - a.f_enter, b.f_exit - a.f_exit
    admit = b.f_enter - a.f_exit                       # 同一量，两个锚点都用它
    d_pre_a, d_post_a = a.f_release - a.f_enter, a.f_exit - a.f_release
    d_pre_b, d_post_b = b.f_release - b.f_enter, b.f_exit - b.f_release
    d30_ok = b.f_d30 is not None
    a30_ok = a.f_d30 is not None
    reach = (b.f_d30 - a.f_exit) if d30_ok else None
    wait = (b.f_release - b.f_d30) if d30_ok else None
    d = {
        "d_enter": _sec(f_enter), "d_exit": _sec(f_exit),
        "d_release": _sec(b.f_release - a.f_release),
        "enter_after_release": _sec(b.f_enter - a.f_release),
        # 进场锚（prev 的量）
        "admit": _sec(admit), "dwell_pre": _sec(d_pre_a), "dwell_post": _sec(d_post_a),
        "dwell_total": _sec(a.f_exit - a.f_enter),
        "closure_enter": _sec(f_enter - (admit + d_pre_a + d_post_a)),
        # 离场锚（next 的量）
        "admit_n": _sec(admit), "dwell_pre_n": _sec(d_pre_b), "dwell_post_n": _sec(d_post_b),
        "closure_exit": _sec(f_exit - (admit + d_pre_b + d_post_b)),
        # D=30 m 锚
        "reach_lag": _sec(reach) if reach is not None else float("nan"),
        "wait_zone": _sec(wait) if wait is not None else float("nan"),
        "tail": _sec(d_post_b),
        "closure_d30": (_sec(f_exit - (reach + wait + d_post_b)) if d30_ok else float("nan")),
        "saturated": bool(d30_ok and b.f_d30 <= a.f_exit),
        # 队列激活：前车在末 30 m 内被扣住 ≥3 s（真排队，不是路过减速）
        "queue_active": bool(a.halted or (a30_ok and (a.f_release - a.f_d30) >= 30)),
        "held_next": bool(b.halted or (d30_ok and (b.f_release - b.f_d30) >= 10)),
        "stop_next": b.halted, "stop_prev": a.halted,
    }
    return d


def q(vals: list[float], p: float) -> float:
    """分位数（近秩、无插值，同 `conn_stop_onset.ColumnStats.q`）。

    **必须先剔 NaN**：`sorted()` 遇到 NaN 会返回非全序列表（实测 3166 个 wait_zone 里
    6 个 NaN 就能把 p50 从 1.70 顶到 9.20），不剔会得到 p50 > p90 的假值。
    """
    s = sorted(x for x in vals if x == x)
    if not s:
        return float("nan")
    return s[min(len(s) - 1, int(len(s) * p))]


def mean(vals: list[float]) -> float:
    return sum(vals) / len(vals) if vals else float("nan")


def nmean(vals: list[float]) -> float:
    """忽略 NaN 的均值（D=30 m 锚点可能缺样本）。"""
    v = [x for x in vals if x == x]
    return sum(v) / len(v) if v else float("nan")


def nvals(vals: list[float]) -> list[float]:
    return [x for x in vals if x == x]


def hist(vals: list[float], hi: float, step: float = HIST_STEP) -> list[int]:
    nb = int(round(2 * hi / step)) + 1
    bins = [0] * nb
    for v in vals:
        if v != v:  # NaN
            continue
        i = int(round((v + hi) / step))
        bins[0 if i < 0 else (nb - 1 if i >= nb else i)] += 1
    return bins


def print_hist(title: str, vals: list[float], hi: float = HIST_HI) -> None:
    v = [x for x in vals if x == x]
    if not v:
        print(f"    {title}: 无样本")
        return
    bins = hist(v, hi)
    peak = max(bins) or 1
    print(f"    {title}（n={len(v)}，0.1 s 分箱，峰值条宽 36）")
    for i, c in enumerate(bins):
        if not c:
            continue
        x = -hi + i * HIST_STEP
        print(f"      {x:+5.1f}..{x + HIST_STEP:+5.1f}s {c:5d}  {'#' * max(1, round(36 * c / peak))}")


def q3(vals: list[float]) -> str:
    return f"{q(vals, Q[0]):6.2f}/{q(vals, Q[1]):6.2f}/{q(vals, Q[2]):6.2f}"


def report(label: str, metric: str, eps: list[Episode], orig: bool) -> dict:
    n = len(eps)
    pairs = pair_up(eps)
    xs = [decompose(p) for p in pairs if p.kind == "cross"]
    ss = [decompose(p) for p in pairs if p.kind == "same"]
    sat = [x for x in xs if x["saturated"]]
    print(f"\n=== {label} · {metric} （{'ORIG' if orig else 'ours'}）===")
    print(f"  穿越 episode = {n}（" + "，".join(
        f"lane{k} = {sum(1 for e in eps if e.lane == k)}" for k in sorted({e.lane for e in eps})) + "）")
    li = [e.entry_lag for e in eps if e.f_last3 is not None]
    lo = [e.exit_lag for e in eps]
    print(f"  采样跨步校验：t_enter−t_last_edge3 p50 {q(li, .5):.3f} s"
          f"    t_exit−末条连接器样本 p50 {q(lo, .5):.3f} s（两者都应为 0.1 s）")
    print(f"  个体服务时间：连接器内停留 p10/p50/p90 = {q3([e.dwell for e in eps])} s"
          f"    末 30 m 入口→离开 p10/p50/p90 = "
          f"{q3([e.t_exit - e.t_d30 for e in eps if e.f_d30 is not None])} s"
          f"（n={sum(1 for e in eps if e.f_d30 is not None)}）")
    print(f"    其中 进→放行 p10/p50/p90 = {q3([e.t_release - e.t_enter for e in eps])}"
          f"    放行→离开 = {q3([e.t_exit - e.t_release for e in eps])}")
    hal = [e for e in eps if e.halted]
    print(f"  连接器内停驶 episode = {len(hal)}/{n} = {100.0 * len(hal) / max(1, n):.1f}%"
          f"    停驶帧数 p50 = {q([float(e.stop_frames) for e in hal], .5):.0f}"
          f"    放行帧进度 p50 = {q([e.pos_release for e in hal if e.pos_release is not None], .5):.2f}"
          f"（0=上游端, conn_len=合流点）")
    print(f"  配对：cross n={len(xs)}（饱和子集 n={len(sat)}）    same n={len(ss)}")
    if not xs:
        return {"label": label, "metric": metric, "n_ep": n, "cross": [], "same": [],
                "n_halt": len(hal), "orig": orig}

    def block(title: str, rows: list[dict]) -> None:
        if not rows:
            return
        print(f"    {title}（n={len(rows)}，p10/p50/p90 + mean）")
        for c in ("d_enter", "d_exit", "d_release", "enter_after_release",
                  "admit", "dwell_pre", "dwell_post",
                  "admit_n", "dwell_pre_n", "dwell_post_n",
                  "reach_lag", "wait_zone", "tail"):
            v = [r[c] for r in rows]
            print(f"      {c:20s} {q3(v)}   mean {nmean(v):6.3f}"
                  + ("" if len(nvals(v)) == len(v) else f"  (非 NaN n={len(nvals(v))})"))
        for c, lab in (("closure_enter", "进场锚恒等"), ("closure_exit", "离场锚恒等"),
                       ("closure_d30", "D30 锚恒等")):
            vals = [abs(r[c]) for r in rows if r[c] == r[c]]
            print(f"      {lab:10s} max|闭合差| = {max(vals) if vals else float('nan'):.1e} s"
                  f"  ⇒ {'PASS' if vals and max(vals) < 1e-6 else ('FAIL' if vals else 'n/a')}")

    block("cross", xs)
    print(f"    cross 里两股同时在连接器内（admit<0）= "
          f"{sum(1 for x in xs if x['admit'] < 0)}/{len(xs)}")
    if ss:
        print(f"    same（单车道饱和节拍）d_enter p10/p50/p90 = {q3([x['d_enter'] for x in ss])} s")
    held = [e for e in eps if e.f_d30 is not None and (e.f_release - e.f_d30) >= 10]
    print(f"  被节点「扣住」≥1 s 的穿越（末 30 m 内 wait_zone ≥ 1 s）= {len(held)}/{len(eps)}"
          f" = {100.0 * len(held) / max(1, len(eps)):.1f}%"
          f"    wait_zone p95/p99 = {q([e.t_release - e.t_d30 for e in eps if e.f_d30 is not None], .95):.2f}/"
          f"{q([e.t_release - e.t_d30 for e in eps if e.f_d30 is not None], .99):.2f} s")
    qa = [x for x in xs if x["queue_active"]]
    block("cross·队列激活子集（前车在末 30 m 内被扣 ≥3 s ⇒ 纯排队放行节拍）", qa)
    block("cross·饱和子集（后车在前车离开时已在末 30 m 内）", sat)
    print("  直方图（cross）")
    for c, hi in (("d_exit", 3.0), ("d_enter", 3.0), ("wait_zone", 3.0), ("tail", 3.0)):
        print_hist(c, [x[c] for x in xs], hi)
    return {"label": label, "metric": metric, "n_ep": n, "n_halt": len(hal), "orig": orig,
            "n_held": len(held), "cross": xs, "sat": sat, "queue": qa, "same": ss}


def dump(label: str, metric: str, eps: list[Episode], pairs: list[Pair], out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    stem = f"{label}_{metric}"
    with open(out / f"{stem}_episodes.csv", "w", encoding="utf-8", newline="") as fh:
        fh.write("vid,from_edge,from_lane,t_last3,t_d30,t_enter,t_release,t_exit,dwell,"
                 "t_release_minus_enter,t_exit_minus_release,entry_lag,exit_lag,"
                 "n_conn_frames,stop_frames,halted\n")
        for e in eps:
            fh.write(f"{e.vid},{e.key[0]},{e.key[1]},{e.t_last3:.3f},{e.t_d30:.3f},{e.t_enter:.3f},"
                     f"{e.t_release:.3f},{e.t_exit:.3f},{e.dwell:.3f},"
                     f"{e.t_release - e.t_enter:.3f},{e.t_exit - e.t_release:.3f},"
                     f"{e.entry_lag:.3f},{e.exit_lag:.3f},{e.n_conn_frames},{e.stop_frames},"
                     f"{int(e.halted)}\n")
    with open(out / f"{stem}_pairs.csv", "w", encoding="utf-8", newline="") as fh:
        cols = ["d_enter", "d_exit", "d_release", "enter_after_release", "admit", "dwell_pre",
                "dwell_post", "admit_n", "dwell_pre_n", "dwell_post_n", "reach_lag",
                "wait_zone", "tail", "closure_enter", "closure_exit", "closure_d30"]
        fh.write("kind,prev_vid,next_vid,prev_lane,next_lane,saturated,stop_prev,stop_next,"
                 + ",".join(cols) + "\n")
        for p in pairs:
            d = decompose(p)
            fh.write(f"{p.kind},{p.prev.vid},{p.nxt.vid},{p.prev.lane},{p.nxt.lane},"
                     f"{int(d['saturated'])},{int(d['stop_prev'])},{int(d['stop_next'])},"
                     + ",".join(f"{d[c]:.3f}" for c in cols) + "\n")
    with open(out / f"{stem}_timeline.json", "w", encoding="utf-8") as fh:
        json.dump([{"vid": e.vid, "from_edge": e.key[0], "from_lane": e.key[1],
                    "t_last3": e.t_last3, "t_d30": e.t_d30, "t_enter": e.t_enter,
                    "t_release": e.t_release, "t_exit": e.t_exit,
                    "t_sec": e.seconds, "progress": e.progress, "speed": e.speeds}
                   for e in eps], fh, ensure_ascii=False)
    print(f"  [out] {out}/{stem}_episodes.csv / _pairs.csv / _timeline.json"
          f"（{len(eps)} episode / {len(pairs)} 配对）")


def print_pin(vid: str, eps: list[Episode]) -> None:
    hits = [e for e in eps if e.vid == vid]
    if not hits:
        print(f"  [pin] 没有车辆 {vid} 的穿越", file=sys.stderr)
    for e in hits:
        print(f"  [pin] vid={e.vid} from={e.key} t_last3={e.t_last3:.1f} t_d30={e.t_d30:.1f} "
              f"t_enter={e.t_enter:.1f} t_release={e.t_release:.1f} t_exit={e.t_exit:.1f}")
        for t, pr, sp in zip(e.seconds, e.progress, e.speeds):
            print(f"    t+{t:4.1f} progress={pr:7.3f} speed={sp:6.3f}" + (" STOPT" if sp < V_HALT else ""))


def print_samples(eps: list[Episode], k: int) -> None:
    for p in [x for x in pair_up(eps) if x.kind == "cross"][:k]:
        print(f"    [sample] prev={p.prev.vid}(lane{p.prev.lane}) next={p.nxt.vid}(lane{p.nxt.lane})")
        for tag, e in (("prev", p.prev), ("next", p.nxt)):
            print(f"      {tag}: t_d30={e.t_d30:.1f} t_enter={e.t_enter:.1f} "
                  f"t_release={e.t_release:.1f} t_exit={e.t_exit:.1f} 内序 "
                  + " ".join(f"{s:.2f}" for s in e.speeds))
        d = decompose(p)
        print(f"      ⇒ Δ_exit {d['d_exit']:.2f} = admit_n {d['admit_n']:.2f} + pre {d['dwell_pre_n']:.2f}"
              f" + post {d['dwell_post_n']:.2f}   |  Δ30 = reach {d['reach_lag']:.2f}"
              f" + wait {d['wait_zone']:.2f} + tail {d['tail']:.2f}")


def cross_table(rows: list[dict], metric: str) -> None:
    rows = [r for r in rows if r["metric"] == metric and r["cross"]]
    if len(rows) < 2:
        return
    print(f"\n=== 跨列对比 · {metric}（秒；格 = p50/mean；Δ_exit 是权威口径） ===")
    for subset, title in (("cross", "全时段"), ("sat", "饱和子集"), ("queue", "队列激活子集")):
        print(f"\n  [{title}]")
        print(f"    {'label':8s} {'n':>5s} {'cnt':>5s} | " + " ".join(
            f"{c:>15s}" for c in ("Δ_enter", "Δ_exit", "reach_lag", "wait_zone", "tail",
                                  "admit_n", "dwell_pre_n", "dwell_post_n")))
        for r in rows:
            xs = r[subset]
            if not xs:
                continue
            cells = []
            for c in ("d_enter", "d_exit", "reach_lag", "wait_zone", "tail",
                      "admit_n", "dwell_pre_n", "dwell_post_n"):
                v = [x[c] for x in xs]
                cells.append(f"{q(v, .5):5.2f}/{nmean(v):5.2f}")
            print(f"    {r['label']:8s} {len(xs):5d} {r['n_ep']:5d} | "
                  + " ".join(f"{c:>15s}" for c in cells))
        base = next((r for r in rows if r["orig"]), rows[0])
        for r in rows:
            if r is base or not r[subset] or not base[subset]:
                continue
            dm = {c: nmean([x[c] for x in r[subset]]) - nmean([x[c] for x in base[subset]])
                  for c in ("d_enter", "d_exit", "reach_lag", "wait_zone", "tail",
                            "admit_n", "dwell_pre_n", "dwell_post_n")}
            s3 = dm["reach_lag"] + dm["wait_zone"] + dm["tail"]
            print(f"    {r['label']} − {base['label']}: Δ(Δ_enter) {dm['d_enter']:+.3f}"
                  f"   Δ(Δ_exit) {dm['d_exit']:+.3f}"
                  f"  = D30 锚[reach {dm['reach_lag']:+.3f} + wait {dm['wait_zone']:+.3f}"
                  f" + tail {dm['tail']:+.3f} = {s3:+.3f}，闭合差 {dm['d_exit'] - s3:+.1e}]")
            s3b = dm["admit_n"] + dm["dwell_pre_n"] + dm["dwell_post_n"]
            print(f"        离场锚[admit_n {dm['admit_n']:+.3f} + dwell_pre_n {dm['dwell_pre_n']:+.3f}"
                  f" + dwell_post_n {dm['dwell_post_n']:+.3f} = {s3b:+.3f}"
                  f"，闭合差 {dm['d_exit'] - s3b:+.1e}]"
                  f"    p50 口径 Δ_exit "
                  f"{q([x['d_exit'] for x in r[subset]], .5) - q([x['d_exit'] for x in base[subset]], .5):+.2f}")
    print("\n  注：mean 口径满足线性恒等（三段可加）；p50 不可加，只作方向参考。")
    print("      「全时段」的间隔含需求空档，受车数影响（mean ≈ 窗口/车数）⇒ 比放行规则只看两个子集。")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="节点 2 放行节拍时间轴 + 0.2 s 差额分解（T-143）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--col", action="append", required=True, metavar="LABEL=CSV")
    ap.add_argument("--metric", choices=("both", "merge", "node"), default="both")
    ap.add_argument("--net", default=str(_REPO / "runs" / "highM_decoded.xml"))
    ap.add_argument("--out-dir", default=None,
                    help="写逐车/逐对产物的目录（省略则只打印、不写盘；避免在仓库里产生临时目录）")
    ap.add_argument("--pin", default=None, help="打印该 vid 的穿越时间轴")
    ap.add_argument("--samples", type=int, default=0, help="打印前 N 个 cross 配对的概要")
    ap.add_argument("--t-min", type=float, default=0.0, help="配对只看 t_enter ≥ 该时刻")
    args = ap.parse_args(argv)

    road_len = onset.road_lengths_from_net(args.net)
    if not road_len:
        print(f"[warn] 读不到路网 {args.net} ⇒ 用内置折线长表", file=sys.stderr)
        road_len = dict(onset.ROAD_LEN)

    metrics = []
    if args.metric in ("both", "node"):
        metrics.append(("node", NODE_KEYS))
    if args.metric in ("both", "merge"):
        metrics.append(("merge", MERGE_KEYS))

    rows: list[dict] = []
    for spec in args.col:
        label, _, path = spec.partition("=")
        try:
            tracks, meta, dt = onset.read_all(path)
        except ValueError as exc:
            print(f"{label}: 表头不合格 —— {exc}", file=sys.stderr)
            return 3
        except OSError as exc:
            print(f"{label}: 读不到 {path}（{exc}）", file=sys.stderr)
            return 1
        if not tracks:
            print(f"{label}: 轨迹为空")
            return 1
        orig = meta["orig"]
        clen = onset.infer_conn_len(path, orig, road_len, dt)
        print(f"\n########## {label}: {path}（{'ORIG' if orig else 'ours'}，dt={dt} s，"
              f"max sim_time={max(tracks[v].t[-1] for v in tracks):.1f} s）")
        print("  conn_len 自标定：" + "  ".join(
            f"{k}={onset.conn_len_of(clen, k):.3f} m({clen[k][2]})" for k in NODE_KEYS))
        for name, keys in metrics:
            eps = episodes_of(tracks, orig, clen, road_len, keys)
            if not eps:
                print(f"  [{name}] 无 episode")
                continue
            rows.append(report(label, name, eps, orig))
            if args.pin:
                print_pin(args.pin, eps)
            if args.samples:
                print_samples(eps, args.samples)
            if args.out_dir:
                dump(label, name, eps, pair_up(eps, args.t_min), Path(args.out_dir))
    for name, _ in metrics:
        cross_table(rows, name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
