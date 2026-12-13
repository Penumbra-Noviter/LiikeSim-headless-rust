#!/usr/bin/env python
"""连接器穿越级「位置差 → 次数差」机制分解探针（T-62A，只读）。

批次 61（`tools/conn_stop_onset.py`）把「原版 493 次连接器停驶」判为跟驰/队列产物，
并把落点收窄为**队列成员集/作用区**：原版停驶点 `D`(到合流点) p50 **26.13 m**（连接器内），
我们默认 p50 **54.63 m**（入口上游 ≈24.5 m），两侧跨 lane 前车相位也差一个连接器。

本工具把「位置差」做成可判的机制检验：以**一次合流连接器穿越**（traversal episode）为分析单元，
测量三段链条并自动判定预注册判据（`.scratch/batch62-t62a/spec.md` §5）：

    ①位置   D_halt p50（AP0 vs ORIG）                       → J0 / J0-部分 / J0-不成立 / J0-未定
    ②到达   P(进场帧另一条连接器被占) = P(peer_occ_in)      → r_occ
    ③条件   P(停 | peer_occ_in)                             → r_cond
    链条   r = P(停)；`r_occ × r_cond` 与 `r` 的偏差 > 2× ⇒ 链条不完整

判据（互斥穷尽，spec §5.2；`m = min(r_occ, r_cond)`、`Δ = |ln r_occ − ln r_cond|`）：

    m < 0.75 ∧ Δ > ln 1.5  → 单因：r_occ 更小 = J2（到达差）/ r_cond 更小 = J1（规则差）
    m < 0.75 ∧ Δ ≤ ln 1.5  → J3（双因）
    m ≥ 0.75               → J4（链条不足，残余在链外）

口径（两侧各自判相位，与 `conn_stop_onset.py` 同源；`CODE_WIKI.md` §8.2/§8.3）
---------------------------------------------------------------------------
* 连接器相位：本实现 `pos < 0`（`from_edge/from_lane` = 上一个路段相位样本）；
  原版 `is_transfer == 1`（`from_edge/from_lane` = CSV 自带列）。
* `D` = 到合流点（连接器末端）的剩余距离；`conn_len` 由位移守恒自标定，不抄 XML 属性。
* 停驶：`speed < 0.1`（`flow_compare` / `stop_dwell` / 批次 61 同口径）。
* 合流组：本路网唯一合流点 `(4,2)`，进口 `(3,2)` / `(3,3)`（`conn_stop_onset.CONNECTORS`）。
* **条件概率一律以 episode 数为分母**，不以帧数/样本数为分母（复合比率口径教训）。

Usage
-----
    python tools/conn_traversal.py \
        --col ORIG=runs/orig_sock_highM/traj.csv \
        --col Z5G5=runs/b37_stopped_hold.csv \
        --col AP0=runs/b62_ap0.csv
    python tools/conn_traversal.py --col AP0=runs/b62_ap0.csv --pin 1_700_1,1074.4

退出码：`0` 正常 / `1` 空轨迹或读不到 / `3` 表头缺列（无位置列或两列并存）。
"""

from __future__ import annotations

import argparse
import math
import statistics
import sys
from collections import defaultdict

import conn_stop_onset as onset

__all__ = ["Episode", "ColumnStats", "build_frames", "episodes_of", "judge_position", "judge_chain"]

DT = onset.DT
V_HALT = onset.V_HALT
ZIP_EXTRA = onset.ZIP_EXTRA
VEH_LEN = onset.VEH_LEN
MERGE_KEYS = tuple(onset.MERGES[(4, 2)])  # ((3,2), (3,3))

# ---- 预注册阈值（spec §5；改这里等于改预注册）--------------------------------
J0_TOL_M = 4.0  # 位置：|ΔD p50| ≤ 4 m ⇒ 归因成立
J0_PART_M = 12.0  # ≤ 12 m ⇒ 部分；> 12 m ⇒ 不成立
R_MAIN = 0.75  # 某因子比值 < 0.75 ⇒ 该因子在缩
LR_SPLIT = math.log(1.5)  # 两因子对数差 > ln1.5 ⇒ 单因主导
PRODUCT_TOL = 2.0  # r_occ×r_cond 与 r 的偏差阈值
MIN_EPISODES = 100  # 少于该数只报方向
NEG_WINDOW = 12  # 负缺口持续性的观察窗（帧；1.2 s，ADR-7 预注册）
K1_MAIN = 0.50  # K1：ORIG 的 persistence ≥3 帧占比下限
K1_OURS = 0.20  # K1：AP0 的同一占比上限
K2_DELTA = 0.15  # K2：两侧占比差 ≤ 该值 ⇒ 判「规则不绑定」
MIN_NEG = 30  # 负缺口 episode 少于该数 ⇒ 只报方向（ADR-7 退化档）
EMERGENCY_DECEL = 8.0  # XML emergencyDecel（两侧同值；地板步 = 8.0 × dt = 0.8 m/s/帧）


class Episode:
    """一次合流连接器穿越（同车、同连接器、时间连续）。"""

    __slots__ = ("vid", "key", "t_in", "v_in", "peer_occ_in", "peer_min_d_in", "peer_speed_in",
                 "zip_gap_in", "halt", "d_halt", "peer_occ_at_halt", "persist")

    def __init__(self, vid: str, key: tuple[int, int], t_in: float, v_in: float) -> None:
        self.vid = vid
        self.key = key
        self.t_in = t_in
        self.v_in = v_in
        self.peer_occ_in = False
        self.peer_min_d_in: float | None = None  # 进场帧**前向** peer 里最大的 D（= 虚拟前车）
        self.peer_speed_in: float | None = None  # 该前向 peer 在进场帧的速度（外生描述量）
        self.zip_gap_in: float | None = None
        self.halt = False
        self.d_halt: float | None = None
        self.peer_occ_at_halt = False
        self.persist: int | None = None  # 负缺口「连续为负」帧数（spec ADR-7 的 K1/K2 判据量）


class ColumnStats:
    """一列的 episode 聚合量（条件概率的全部分母都是 episode 数）。"""

    def __init__(self, label: str, orig: bool) -> None:
        self.label = label
        self.orig = orig
        self.n_ep = 0
        self.n_halt = 0
        self.n_occ = 0  # 进场帧另一条连接器被占的 episode 数
        self.n_halt_and_occ = 0
        self.n_halt_and_empty = 0
        self.n_occ_and_empty = 0
        self.n_occ_neg = 0  # 进场 peer 在 **且** 进场 zip 缺口已为负（几何上已绑定）
        self.n_halt_occ_neg = 0
        self.persists: list[int] = []  # 负缺口 episode 的缺口「连续为负」帧数（到离场为止）
        self.persist_short = 0  # 负缺口 episode 里 persistence < 1（进场帧之后立刻转正）
        self.need: list[int] = []  # 每个负缺口 episode 需要多少帧才能用地板减速度把 v_in 消到 0
        self.halt_possible = 0  # persistence ≥ need 的 episode 数
        self.halt_possible_halted = 0  # 其中真的停了的数量
        self.d_halts: list[float] = []
        self.v_ins: list[float] = []
        self.zip_gaps: list[float] = []
        self.zip_gap_neg = 0
        self.halt_peer_occ = 0  # 停驶起点帧另一条连接器被占的次数
        self.peer_speeds: list[float] = []  # 进场帧前向 peer 的速度（外生描述量）
        self.double_frames = 0
        self.group_frames = 0
        self.occ_hist = [0, 0, 0]  # 同帧合流组内车数 0 / 1 / ≥2

    def merge(self, ep: Episode) -> None:
        self.n_ep += 1
        self.v_ins.append(ep.v_in)
        if ep.peer_occ_in:
            self.n_occ += 1
        if ep.peer_speed_in is not None:
            self.peer_speeds.append(ep.peer_speed_in)
        if ep.zip_gap_in is not None:
            self.zip_gaps.append(ep.zip_gap_in)
            if ep.zip_gap_in < 0.0:
                self.zip_gap_neg += 1
        if ep.peer_occ_in and ep.zip_gap_in is not None and ep.zip_gap_in < 0.0:
            self.n_occ_neg += 1
            if ep.halt:
                self.n_halt_occ_neg += 1
            if ep.persist is not None:
                self.persists.append(ep.persist)
                if ep.persist < 1:
                    self.persist_short += 1
                need = max(0, math.ceil(ep.v_in / (EMERGENCY_DECEL * DT)))
                self.need.append(need)
                if ep.persist >= need:
                    self.halt_possible += 1
                    if ep.halt:
                        self.halt_possible_halted += 1
        if ep.halt:
            self.n_halt += 1
            self.d_halts.append(ep.d_halt)  # type: ignore[arg-type]
            if ep.peer_occ_at_halt:
                self.halt_peer_occ += 1
            if ep.peer_occ_in:
                self.n_halt_and_occ += 1
            else:
                self.n_halt_and_empty += 1
        elif ep.peer_occ_in:
            self.n_occ_and_empty += 1

    # ---- 派生量 -----------------------------------------------------------
    @property
    def p_halt(self) -> float | None:
        return self.n_halt / self.n_ep if self.n_ep else None

    @property
    def p_occ(self) -> float | None:
        return self.n_occ / self.n_ep if self.n_ep else None

    @property
    def p_halt_given_occ(self) -> float | None:
        return self.n_halt_and_occ / self.n_occ if self.n_occ else None

    @property
    def p_halt_given_empty(self) -> float | None:
        denom = self.n_ep - self.n_occ
        return self.n_halt_and_empty / denom if denom else None

    @property
    def p_halt_given_occ_neg(self) -> float | None:
        """进场即负缺口（几何上已绑定）时的条件命中率——**事后三分分解**，不改 J1–J4。"""
        return self.n_halt_occ_neg / self.n_occ_neg if self.n_occ_neg else None

    def q(self, vals: list[float], p: float) -> float | None:
        if not vals:
            return None
        s = sorted(vals)
        return s[min(len(s) - 1, int(len(s) * p))]


def build_frames(tracks: dict, orig: bool, clen: dict, road_len: dict, dt: float = DT) -> dict:
    """帧号 → 该帧处于合流连接器相位的 [(vid, key, D, speed)]（只收 (3,2)/(3,3)）。

    帧号 = `round(t / dt)`：原版 `sim_time` 带 ±1e-4 抖动（`2048.1001`），
    用帧号而不是原始时刻作键，跨车对齐才不会漏人（批次 62 §62.1 的容差修正）。
    """
    frames: dict[int, list[tuple[str, tuple[int, int], float, float]]] = defaultdict(list)
    for vid, tr in tracks.items():
        for j in range(len(tr.t)):
            if not tr.conn[j]:
                continue
            key = (tr.fedge[j], tr.flane[j])
            if key not in MERGE_KEYS:
                continue
            to_edge, to_lane = onset.CONNECTORS[key]
            d = onset.dist_to_merge(tr, j, orig, clen, road_len, to_edge, to_lane)
            frames[_frame_of(tr.t[j], dt)].append((vid, key, d, tr.speed[j]))
    return frames


def _frame_of(t: float, dt: float = DT) -> int:
    """时刻 → 帧号（容差见 `build_frames`）。"""
    return int(round(t / dt))


def episodes_of(tracks: dict, orig: bool, clen: dict, road_len: dict, frames: dict,
                dt: float = DT) -> list[Episode]:
    """切 episode 并填 §4.1 字段；进场帧取另一条合流连接器的最小 `D` 作 zip 前车。"""
    out: list[Episode] = []
    for vid, tr in tracks.items():
        n = len(tr.t)
        j = 0
        while j < n:
            key = (tr.fedge[j], tr.flane[j]) if tr.conn[j] else None
            if key not in MERGE_KEYS:
                j += 1
                continue
            k = j
            to_edge, to_lane = onset.CONNECTORS[key]
            # 连续性由**本车样本相邻**保证（同一 Track 内样本逐帧排列）；
            # 不再比 `Δt == dt`：原版 sim_time 带 ±1e-4 抖动会把整段穿越切碎成单帧 episode。
            while k + 1 < n and tr.conn[k + 1] and (tr.fedge[k + 1], tr.flane[k + 1]) == key:
                k += 1
            t_in = round(tr.t[j], 3)
            f_in = _frame_of(tr.t[j], dt)
            ep = Episode(vid, key, t_in, tr.speed[j])
            d_me = onset.dist_to_merge(tr, j, orig, clen, road_len, to_edge, to_lane)
            peer_rows = [(d, sp) for (v2, k2, d, sp) in frames.get(f_in, []) if k2 != key]
            peer_ds = [d for (d, _sp) in peer_rows]
            if peer_ds:
                ep.peer_occ_in = True
                # 虚拟前车 = **排在自己前面**（D 更小）里最近的那辆（与 `zipper_constraints`
                # 排序后只给后车加约束同语义）。取全局最小 D 会把「peer 在后面」也算成负缺口。
                ahead = [(d, sp) for (d, sp) in peer_rows if d < d_me]
                if ahead:
                    ep.peer_min_d_in, ep.peer_speed_in = max(ahead, key=lambda x: x[0])
                    ep.zip_gap_in = (d_me - ep.peer_min_d_in) - VEH_LEN - ZIP_EXTRA
            if ep.zip_gap_in is not None and ep.zip_gap_in < 0.0:
                ep.persist = _persistence(tracks, frames, vid, j, k, key, tr, orig, clen,
                                          road_len, to_edge, to_lane, dt)
            for q in range(j, k + 1):
                if tr.speed[q] < V_HALT:
                    ep.halt = True
                    ep.d_halt = onset.dist_to_merge(tr, q, orig, clen, road_len, to_edge, to_lane)
                    f_h = _frame_of(tr.t[q], dt)
                    ep.peer_occ_at_halt = any(k2 != key for (_v, k2, _d, _s) in frames.get(f_h, []))
                    break
            out.append(ep)
            j = k + 1
    return out


def _persistence(tracks: dict, frames: dict, vid: str, j: int, k: int, key: tuple[int, int],
                 tr, orig: bool, clen: dict, road_len: dict, to_edge: int, to_lane: int,
                 dt: float) -> int:
    """负缺口 episode 的「连续为负」帧数（从进场帧起，**到本段穿越结束为止**）。

    ADR-7 的量：缺口一直负 ⇒ 对侧车一直慢（peer 动态）；缺口马上转正 ⇒「压不压得下去」
    取决于我方钳位。上限 = 本段穿越长度（车一旦离开连接器就停表）——**不设固定窗口**，
    否则 `p50 = 窗口值` 会把「持续到离场」与「窗口刚好」混为一谈。
    """
    n = 0
    for q in range(j, k + 1):
        f_q = _frame_of(tr.t[q], dt)
        d_me = onset.dist_to_merge(tr, q, orig, clen, road_len, to_edge, to_lane)
        ahead = [d for (_v, k2, d, _s) in frames.get(f_q, []) if k2 != key and d < d_me]
        if not ahead:
            break
        if (d_me - max(ahead)) - VEH_LEN - ZIP_EXTRA < 0.0:
            n += 1
        else:
            break
    return n


def frame_occupancy(frames: dict, stats: ColumnStats) -> None:
    """帧级占用（替代口径：只作队列结构的描述，不参与 §5.2 判据）。"""
    for rows in frames.values():
        stats.group_frames += 1
        n = len(rows)
        stats.occ_hist[0 if n == 0 else (1 if n == 1 else 2)] += 1
        keys = {k for (_v, k, _d, _s) in rows}
        if len(keys) >= 2:
            stats.double_frames += 1


def judge_position(d_ap0: float | None, n_ap0: int, d_orig: float | None) -> tuple[str, float | None]:
    """§5.1：位置归因（互斥穷尽，含未定/部分）。"""
    if n_ap0 == 0 or d_ap0 is None:
        return "J0-未定", None
    if d_orig is None:
        return "J0-未定", None
    diff = abs(d_ap0 - d_orig)
    if diff <= J0_TOL_M:
        return "J0", diff
    if diff <= J0_PART_M:
        return "J0-部分", diff
    return "J0-不成立", diff


def _safe_log(x: float) -> float:
    return math.log(max(x, 1e-9))


def judge_chain(ap0: ColumnStats, orig: ColumnStats) -> tuple[str, dict]:
    """§5.2：次数差的机制归属（互斥穷尽，含 J-退化 / J-不适用）。"""
    detail: dict = {}
    p0, p1 = ap0.p_halt, orig.p_halt
    o0, o1 = ap0.p_occ, orig.p_occ
    c0, c1 = ap0.p_halt_given_occ, orig.p_halt_given_occ
    detail.update({"p_ap0": p0, "p_orig": p1, "occ_ap0": o0, "occ_orig": o1,
                   "cond_ap0": c0, "cond_orig": c1,
                   "cond_neg_ap0": ap0.p_halt_given_occ_neg, "cond_neg_orig": orig.p_halt_given_occ_neg,
                   "geo_ap0": (ap0.n_occ_neg / ap0.n_occ) if ap0.n_occ else None,
                   "geo_orig": (orig.n_occ_neg / orig.n_occ) if orig.n_occ else None,
                   "n_occ_neg_ap0": ap0.n_occ_neg, "n_occ_neg_orig": orig.n_occ_neg})
    if ap0.n_halt == 0:
        detail["why"] = ("本列在合流连接器内零停驶（停驶发生在作用区外）⇒ 链条不可比"
                         "（spec §5.3 退化路径的事后补充）")
        return "J-不适用", detail
    r = (p0 / p1) if (p0 is not None and p1) else None
    r_occ = (o0 / o1) if (o0 is not None and o1) else None
    r_cond = (c0 / c1) if (c0 is not None and c1) else None
    detail.update({"r": r, "r_occ": r_occ, "r_cond": r_cond})
    if r_occ is None or r_cond is None:
        detail["why"] = "条件概率分母为 0（退化路径 §5.3）"
        return "J-退化", detail
    if r_occ == 0.0 or r_cond == 0.0:
        if r_cond == 0.0 and r_occ >= R_MAIN:
            return "J1", detail
        if r_occ == 0.0 and r_cond >= R_MAIN:
            return "J2", detail
        return "J3", detail
    m = min(r_occ, r_cond)
    gap = abs(_safe_log(r_occ) - _safe_log(r_cond))
    if r is not None and r > 0:
        detail["product_ratio"] = (r_occ * r_cond) / r
    if m < R_MAIN and gap > LR_SPLIT:
        return ("J2" if r_occ < r_cond else "J1"), detail
    if m < R_MAIN:
        return "J3", detail
    return "J4", detail


def share_persist_ge3(st: ColumnStats, k: int = 3) -> float | None:
    """负缺口 episode 里「缺口连续为负 ≥ k 帧」的占比（ADR-7 的 K1/K2 判据量）。"""
    if not st.persists:
        return None
    return sum(1 for p in st.persists if p >= k) / len(st.persists)


def judge_neg(ap0: ColumnStats, orig: ColumnStats) -> tuple[str, dict]:
    """ADR-7 §预注册：K1（peer/队列动态）/ K2（规则不绑定）/ K3（混合）/ 样本不足。

    ⚠ 预注册的统计量是「persistence ≥ 3 帧占比」，实测两侧都饱和在 ~0.99 ⇒ **该统计量零判别力**。
    因此本函数同时给出**有判别力**的派生量 `stop_possible`（`persistence ≥ v_in / (8.0×dt)`，
    即「负缺口持续得够不够把进场速度用 0.8 m/s/帧 的地板磨到 0」），并在判定档里
    按 `stop_possible` 的差重新表述——**这是事后追加，不改预注册结论的档名，只标注它已饱和**。
    """
    detail: dict = {"share3_ap0": share_persist_ge3(ap0), "share3_orig": share_persist_ge3(orig),
                    "n_neg_ap0": len(ap0.persists), "n_neg_orig": len(orig.persists),
                    "pers_ap0": ap0.q([float(p) for p in ap0.persists], 0.5),
                    "pers_orig": orig.q([float(p) for p in orig.persists], 0.5),
                    "need_ap0": ap0.q([float(p) for p in ap0.need], 0.5),
                    "need_orig": orig.q([float(p) for p in orig.need], 0.5),
                    "possible_ap0": (ap0.halt_possible / len(ap0.persists)) if ap0.persists else None,
                    "possible_orig": (orig.halt_possible / len(orig.persists)) if orig.persists else None,
                    "given_possible_ap0": (ap0.halt_possible_halted / ap0.halt_possible) if ap0.halt_possible else None,
                    "given_possible_orig": (orig.halt_possible_halted / orig.halt_possible) if orig.halt_possible else None}
    if len(ap0.persists) < MIN_NEG or len(orig.persists) < MIN_NEG:
        return "K-样本不足", detail
    s0, s1 = detail["share3_ap0"], detail["share3_orig"]
    if s1 >= K1_MAIN and s0 < K1_OURS:
        return "K1", detail
    if abs(s1 - s0) <= K2_DELTA:
        return "K2*", detail  # 预注册档名 K2；带 * = 该档的判别统计量已饱和（见 docstring）
    return "K3", detail


def print_column(st: ColumnStats) -> None:
    def f(x: float | None, w: int = 6, p: int = 3) -> str:
        return "  n/a " if x is None else f"{x:{w}.{p}f}"

    print(f"=== {st.label} ({'ORIG' if st.orig else 'ours'}) ===")
    print(f"  合流连接器穿越 episode（(3,2)+(3,3)）= {st.n_ep}"
          f"   含停驶 = {st.n_halt}   P(halt) = {f(st.p_halt)}")
    print(f"  进场帧另一条连接器被占 P(peer_occ_in) = {f(st.p_occ)}  ({st.n_occ}/{st.n_ep})")
    print(f"  P(halt | peer_occ_in) = {f(st.p_halt_given_occ)}  ({st.n_halt_and_occ}/{st.n_occ})"
          f"    P(halt | peer_empty) = {f(st.p_halt_given_empty)}  ({st.n_halt_and_empty}/{st.n_ep - st.n_occ})")
    print(f"  进场 zip 缺口（peer 在时）：n={len(st.zip_gaps)}"
          f" p10/p50/p90 = {f(st.q(st.zip_gaps, 0.1))}/{f(st.q(st.zip_gaps, 0.5))}/{f(st.q(st.zip_gaps, 0.9))}"
          f"    负值占比 {100.0 * st.zip_gap_neg / len(st.zip_gaps) if st.zip_gaps else 0:.1f}%")
    print(f"  进场速度 v_in p50 = {f(st.q(st.v_ins, 0.5))}"
          f"    前向 peer 速度 p50 = {f(st.q(st.peer_speeds, 0.5))}（n={len(st.peer_speeds)}）"
          f"    停驶起点 D p10/p50/p90 = {f(st.q(st.d_halts, 0.1))}/{f(st.q(st.d_halts, 0.5))}/{f(st.q(st.d_halts, 0.9))}")
    print(f"  停驶起点帧另一条连接器被占 = {st.halt_peer_occ}/{st.n_halt}"
          f"   帧级占用（替代口径）0/1/≥2 = {st.occ_hist}，两条同时被占帧 = {st.double_frames}")
    print(f"  事后三分：进场即负缺口 P(zip_gap_in<0 | peer_occ) = "
          f"{f(st.n_occ_neg / st.n_occ if st.n_occ else None)}  ({st.n_occ_neg}/{st.n_occ})"
          f"    P(halt | peer_occ ∧ 负缺口) = {f(st.p_halt_given_occ_neg)}  ({st.n_halt_occ_neg}/{st.n_occ_neg})")
    if st.persists:
        ge3 = share_persist_ge3(st)
        pv = [float(p) for p in st.persists]
        print(f"  负缺口持续性（到离场为止）：n={len(pv)}  ≥3 帧占比 {f(ge3)}"
              f"  连续为负帧数 p25/p50/p75 = {f(st.q(pv, 0.25), 5, 1)}/{f(st.q(pv, 0.5), 5, 1)}/{f(st.q(pv, 0.75), 5, 1)}"
              f"   立刻转正占比 {100.0 * st.persist_short / len(pv):.1f}%")
        pos = st.halt_possible / len(pv)
        given = st.halt_possible_halted / st.halt_possible if st.halt_possible else None
        print(f"  「磨得下来」判据：need p50 = {f(st.q([float(n) for n in st.need], 0.5), 5, 1)} 帧"
              f"    persistence ≥ need 占比 {f(pos)}"
              f"    其中真停 {f(given)}（{st.halt_possible_halted}/{st.halt_possible}）")
    if st.n_ep < MIN_EPISODES:
        print(f"  ⚠ episode 数 {st.n_ep} < {MIN_EPISODES} ⇒ 只报方向，不作点估计")


def print_pin(pin: str, tracks: dict, orig: bool, clen: dict, road_len: dict, frames: dict,
              dt: float = DT) -> int:
    """单点复现：episode 上下文 + 进场帧两条连接器状态。"""
    vid, _, ts = pin.partition(",")
    t = round(float(ts), 3)
    tr = tracks.get(vid)
    if tr is None:
        print(f"  [pin] 轨迹里没有车辆 {vid}", file=sys.stderr)
        return 1
    j = onset._index_at(tr, t, dt / 2.0)  # 容差 = 半步：原版 sim_time 有 ±1e-4 抖动
    if j is None:
        print(f"  [pin] 车辆 {vid} 在 t={t} 没有样本", file=sys.stderr)
        return 1
    key = (tr.fedge[j], tr.flane[j]) if tr.conn[j] else None
    f_now = _frame_of(tr.t[j], dt)
    print(f"  [pin] vehicle={vid} t={t} conn={tr.conn[j]} from={key} pos={tr.p[j]:.3f} speed={tr.speed[j]:.3f}")
    for (v2, k2, d, sp) in sorted(frames.get(f_now, []), key=lambda x: x[2]):
        print(f"    {'self' if v2 == vid else 'peer'} {v2} key={k2} D={d:8.3f} speed={sp:6.3f}")
    if key is None:
        return 0
    conn = onset.CONNECTORS.get(key)
    if conn is None:
        print(f"  [pin] {key} 不在连接器表里（不是本工具分析的合流连接器）")
        return 0
    to_edge, to_lane = conn
    d_me = onset.dist_to_merge(tr, j, orig, clen, road_len, to_edge, to_lane)
    ahead = [d for (v2, k2, d, _s) in frames.get(f_now, []) if k2 != key and d < d_me]
    if ahead:
        print(f"    zip 缺口 = {d_me - max(ahead) - VEH_LEN - ZIP_EXTRA:.3f}"
              f"（D_me {d_me:.3f} − 前向 peer D {max(ahead):.3f} − 车长 {VEH_LEN:.1f} − extra {ZIP_EXTRA:.1f}）")
    else:
        behind = [d for (v2, k2, d, _s) in frames.get(f_now, []) if k2 != key]
        print("    zip 缺口 = " + ("无 peer（另一条连接器本帧为空）" if not behind
                                   else "无**前向** peer（对侧车都在自己后面 ⇒ 构不成约束）"))
    print(f"    复现：python tools/conn_traversal.py --col {vid}=<csv> --pin {vid},{t}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="连接器穿越级机制分解探针（T-62A）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--col", action="append", default=[], metavar="LABEL=CSV",
                    help="一列：LABEL=路径（可重复；首个含 ORIG 的列作基线）")
    ap.add_argument("--net", default="runs/highM_decoded.xml")
    ap.add_argument("--pin", default=None, help="单点复现：vid,t（配合单列使用）")
    args = ap.parse_args(argv)
    if not args.col:
        ap.error("至少给一个 --col LABEL=CSV")
    road_len = onset.road_lengths_from_net(args.net)
    if not road_len:
        print(f"[warn] 读不到路网 {args.net} ⇒ 用内置折线长表", file=sys.stderr)
        road_len = dict(onset.ROAD_LEN)

    cols: list[ColumnStats] = []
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
        frames = build_frames(tracks, orig, clen, road_len)
        st = ColumnStats(label, orig)
        for ep in episodes_of(tracks, orig, clen, road_len, frames, dt):
            st.merge(ep)
        frame_occupancy(frames, st)
        print_column(st)
        if args.pin:
            return print_pin(args.pin, tracks, orig, clen, road_len, frames, dt)
        cols.append(st)

    if len(cols) < 2:
        return 0
    base = next((c for c in cols if c.orig), cols[0])
    for st in cols:
        if st is base:
            continue
        print(f"\n--- {st.label} vs {base.label} ---")
        tag, diff = judge_position(st.q(st.d_halts, 0.5), st.n_halt, base.q(base.d_halts, 0.5))
        dtxt = "n/a" if diff is None else f"{diff:.2f} m"
        print(f"  J0 位置：D_halt p50 {st.q(st.d_halts, 0.5) if st.d_halts else float('nan'):.2f}"
              f" vs {base.q(base.d_halts, 0.5) if base.d_halts else float('nan'):.2f}"
              f"  |Δ| = {dtxt} ⇒ **{tag}**")
        jt, detail = judge_chain(st, base)
        def g(k: str, p: int = 3) -> str:
            v = detail.get(k)
            return "n/a" if v is None else f"{v:.{p}f}"
        print(f"  J1–J4 链条：r={g('r')}  r_occ={g('r_occ')}  r_cond={g('r_cond')}"
              f"  乘积自洽 r_occ×r_cond/r={g('product_ratio', 2)}（偏差 > {PRODUCT_TOL:.0f}× ⇒ 链条不完整）")
        print(f"    ⇒ **{jt}**")
        if jt in ("J-退化", "J-不适用"):
            print(f"    原因：{detail.get('why')}")
        if st.n_occ_neg or base.n_occ_neg:
            print(f"    事后三分（不改 J1–J4）：P(负缺口 | peer_occ) {g('geo_ap0')} vs {g('geo_orig')}"
                  f"   P(halt | peer_occ ∧ 负缺口) {g('cond_neg_ap0')} vs {g('cond_neg_orig')}")
        kt, kd = judge_neg(st, base)
        def g2(k: str, p: int = 3) -> str:
            v = kd.get(k)
            return "n/a" if v is None else f"{v:.{p}f}"
        print(f"  ADR-7 负缺口持续性：≥3 帧占比 {g2('share3_ap0')} vs {g2('share3_orig')}"
              f"（n={kd['n_neg_ap0']}/{kd['n_neg_orig']}）⇒ **{kt}**")
        print(f"    判据量的判别力：persistence p50 {g2('pers_ap0', 1)} vs {g2('pers_orig', 1)} 帧"
              f"（need p50 {g2('need_ap0', 1)} vs {g2('need_orig', 1)} 帧）"
              f"  「磨得下来」占比 {g2('possible_ap0')} vs {g2('possible_orig')}"
              f"  其中真停 {g2('given_possible_ap0')} vs {g2('given_possible_orig')}")
        if st.n_halt:
            print(f"    （{st.label} 有停驶，可交叉核对：停驶起点帧 peer 被占 {st.halt_peer_occ}/{st.n_halt}）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
