#!/usr/bin/env python
"""进场上下文探针：为什么「对面那辆车」在进场时刻快一倍（T-64A，只读）。

批次 63 把 `P(halt)` 拆成三因子，发现**第三因子（给定「磨得下来」时的真停率）两侧几乎相同**
⇒ 规则侧关闭；剩余差异落在两个外生量上：`v_in`（12.3 vs 14.0）与**前向 peer 速度**
（**3.50 vs 6.72 m/s**）。本工具只回答后者：**为什么我们进场那一刻，对面那辆车快一倍？**

分析单元 = 一次「有前向 peer 的合流连接器穿越」episode（与批次 62/63 同口径）。每条 episode 记：

| 字段 | 定义 |
|---|---|
| `v_in` / `peer_speed_in` | 进场帧本车速度 / **前向** peer 速度（`D` 更小者里最近的一辆） |
| `peer_d_in` / `peer_frames_in_conn` | peer 的 `D` / peer 在本连接器里**连续停留到该帧**的样本数 |
| `peer_own_leader` | peer 自己在本连接器内的前车（同 key、`D` 更小）→ gap / speed |
| `ego_pre_leader` | ego 进场**前一帧**（仍在路段）同 `(edge,lane)` 的前车 → gap / speed |
| `zip_gap_in` / `halt` / `persistence` | 与批次 62/63 同义 |

判据（`ADR-8` / spec §2，互斥且穷尽）
------------------------------------
    L0 派生量闭合： persistence ≈ round((v_in − peer_speed)/0.8)
    L1 相位差    ： ego 进场时 peer 已更深/更久
    L2 peer 队列 ： peer 被自己连接器里的前车压着
    L3 ego 上游  ： ego 进场前同车道前车更近（串行排队）
    L4 未解释    ： 都不命中

Usage
-----
    python tools/entry_context.py \
        --col ORIG=runs/orig_sock_highM/traj.csv \
        --col AP0=runs/b62_ap0.csv
    python tools/entry_context.py --col AP0=runs/b62_ap0.csv --pin 1_700_1,1074.4

退出码：`0` 正常 / `1` 空轨迹或读不到 / `3` 表头缺列（无位置列或两列并存）。
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict

import conn_stop_onset as onset
import conn_traversal as ct

__all__ = ["EpCtx", "ColStats", "episodes_ctx", "judge_L0", "judge_context"]

DT = onset.DT
V_HALT = onset.V_HALT
VEH_LEN = onset.VEH_LEN
ZIP_EXTRA = onset.ZIP_EXTRA
MergeKeys = ct.MERGE_KEYS
# ---- 预注册阈值（spec §2；改这里等于改预注册）--------------------------------
L0_TOL = 2  # 帧
L0_SHARE = 0.60  # 「|差| ≤ L0_TOL」的 episode 占比下限
L1_FRAMES = 2  # peer 已多停留帧数
L1_D = 3.0  # 或 peer D 更小（米）
L2_GAP = 5.0  # peer 自己的前车 gap 更小（米）
L2_SPEED = 2.0  # 或更慢（m/s）
L3_GAP = 5.0  # ego 上游前车 gap 更小（米）
MIN_EP = 30  # 少于该数只报方向


class EpCtx:
    """一次带前向 peer 的穿越 + 进场上下文。"""

    __slots__ = ("vid", "key", "t_in", "v_in", "peer_vid", "peer_speed_in", "peer_d_in",
                 "peer_frames_in_conn", "peer_gap", "peer_leader_speed",
                 "peer_zip_gap", "peer_zip_leader_speed", "peer_ahead", "group_n",
                 "ego_gap_pre", "ego_leader_speed_pre", "zip_gap_in", "halt", "persist")

    def __init__(self, vid: str, key: tuple[int, int], t_in: float, v_in: float) -> None:
        self.vid = vid
        self.key = key
        self.t_in = t_in
        self.v_in = v_in
        self.peer_vid: str | None = None
        self.peer_speed_in: float | None = None
        self.peer_d_in: float | None = None
        self.peer_frames_in_conn: int | None = None
        self.peer_gap: float | None = None
        self.peer_leader_speed: float | None = None
        # peer 自己的**合流前车**（跨 lane，`D` 更小里最近）——L2 的可观测替代（事后补充）
        self.peer_zip_gap: float | None = None
        self.peer_zip_leader_speed: float | None = None
        self.peer_ahead = 0  # peer 前方的合流组车数（D 更小）
        self.group_n = 0  # 该帧合流组总车数（含 ego 与 peer）
        self.ego_gap_pre: float | None = None
        self.ego_leader_speed_pre: float | None = None
        self.zip_gap_in: float | None = None
        self.halt = False
        self.persist: int | None = None


class ColStats:
    def __init__(self, label: str, orig: bool) -> None:
        self.label = label
        self.orig = orig
        self.n = 0
        self.v_ins: list[float] = []
        self.peer_speeds: list[float] = []
        self.peer_ds: list[float] = []
        self.peer_frames: list[int] = []
        self.peer_gaps: list[float] = []
        self.peer_leader_speeds: list[float] = []
        self.peer_zip_gaps: list[float] = []
        self.peer_zip_leader_speeds: list[float] = []
        self.peer_ahead_counts: list[int] = []  # peer 前方（D 更小）的合流组车数
        self.group_counts: list[int] = []  # 该帧合流组总车数
        self.group_open = 0  # 该帧「两条连接器都有车」的 episode 数
        self.entry_frames: list[int] = []  # 合流连接器进场帧（全列，用于到达节拍）
        self.ego_gaps: list[float] = []
        self.ego_leader_speeds: list[float] = []
        self.persists: list[int] = []
        self.l0_ok = 0

    def add(self, ep: EpCtx) -> None:
        self.n += 1
        self.v_ins.append(ep.v_in)
        if ep.peer_speed_in is not None:
            self.peer_speeds.append(ep.peer_speed_in)
        if ep.peer_d_in is not None:
            self.peer_ds.append(ep.peer_d_in)
        if ep.peer_frames_in_conn is not None:
            self.peer_frames.append(ep.peer_frames_in_conn)
        if ep.peer_gap is not None:
            self.peer_gaps.append(ep.peer_gap)
        if ep.peer_leader_speed is not None:
            self.peer_leader_speeds.append(ep.peer_leader_speed)
        if ep.peer_zip_gap is not None:
            self.peer_zip_gaps.append(ep.peer_zip_gap)
        if ep.peer_zip_leader_speed is not None:
            self.peer_zip_leader_speeds.append(ep.peer_zip_leader_speed)
        self.peer_ahead_counts.append(ep.peer_ahead)
        self.group_counts.append(ep.group_n)
        if ep.ego_gap_pre is not None:
            self.ego_gaps.append(ep.ego_gap_pre)
        if ep.ego_leader_speed_pre is not None:
            self.ego_leader_speeds.append(ep.ego_leader_speed_pre)
        if ep.persist is not None:
            self.persists.append(ep.persist)
            pred = max(0, round((ep.v_in - (ep.peer_speed_in or 0.0)) / 0.8))
            if abs(pred - ep.persist) <= L0_TOL:
                self.l0_ok += 1

    def q(self, vals: list[float], p: float) -> float | None:
        if not vals:
            return None
        s = sorted(vals)
        return s[min(len(s) - 1, int(len(s) * p))]


def _lane_index(tracks: dict, road_len: dict, dt: float) -> dict:
    """帧号 → {edge3 的 (lane): [(pos, speed, vid)]}（只索引合流进口 edge3 的 2/3 道）。"""
    idx: dict[int, dict[int, list[tuple[float, float, str]]]] = defaultdict(lambda: defaultdict(list))
    for vid, tr in tracks.items():
        for j in range(len(tr.t)):
            if tr.conn[j] or tr.edge[j] != 3 or tr.lane[j] not in (2, 3):
                continue
            idx[ct._frame_of(tr.t[j], dt)][tr.lane[j]].append((tr.p[j], tr.speed[j], vid))
    return idx


def _run_starts(tr) -> list[int]:
    """每个样本所属「连接器连续段」的起始下标（peer 已停留帧数用）。"""
    out = [0] * len(tr.t)
    start = 0
    for j in range(len(tr.t)):
        if j == 0 or not tr.conn[j]:
            start = j
        out[j] = start
    return out


def episodes_ctx(tracks: dict, orig: bool, clen: dict, road_len: dict, frames: dict,
                 lane_idx: dict, dt: float) -> list[EpCtx]:
    starts = {vid: _run_starts(tr) for vid, tr in tracks.items()}
    out: list[EpCtx] = []
    for vid, tr in tracks.items():
        n = len(tr.t)
        j = 0
        while j < n:
            key = (tr.fedge[j], tr.flane[j]) if tr.conn[j] else None
            if key not in MergeKeys:
                j += 1
                continue
            k = j
            while k + 1 < n and tr.conn[k + 1] and (tr.fedge[k + 1], tr.flane[k + 1]) == key:
                k += 1
            to_edge, to_lane = onset.CONNECTORS[key]
            d_me = onset.dist_to_merge(tr, j, orig, clen, road_len, to_edge, to_lane)
            f_in = ct._frame_of(tr.t[j], dt)
            ahead = [(d, sp, v) for (v, k2, d, sp) in frames.get(f_in, []) if k2 != key and d < d_me]
            if ahead:
                ep = EpCtx(vid, key, round(tr.t[j], 3), tr.speed[j])
                pd, ps, pv = max(ahead, key=lambda x: x[0])
                ep.peer_vid, ep.peer_speed_in, ep.peer_d_in = pv, ps, pd
                ep.zip_gap_in = (d_me - pd) - VEH_LEN - ZIP_EXTRA
                p_track = tracks.get(pv)
                if p_track is not None:
                    pj = onset._nearest_index(p_track, tr.t[j], dt / 2.0)
                    if pj is not None:
                        ep.peer_frames_in_conn = pj - starts[pv][pj]
                        # peer 自己在本连接器内的前车（同 key、D 更小里最近）
                        pkey = (p_track.fedge[pj], p_track.flane[pj])
                        plead = [(d, sp) for (v2, k2, d, sp) in frames.get(f_in, []) if k2 == pkey and d < pd]
                        if plead:
                            ld, ls = max(plead, key=lambda x: x[0])
                            ep.peer_gap = (pd - ld) - VEH_LEN
                            ep.peer_leader_speed = ls
                        # peer 的**合流前车**（任意 key，D 更小里最近）——它才是把 peer 压慢的那辆
                        zlead = [(d, sp) for (v2, k2, d, sp) in frames.get(f_in, [])
                                 if d < pd and v2 != pv]
                        ep.peer_ahead = len(zlead)
                        ep.group_n = len(frames.get(f_in, []))
                        if zlead:
                            zd, zs = max(zlead, key=lambda x: x[0])
                            ep.peer_zip_gap = (pd - zd) - VEH_LEN - ZIP_EXTRA
                            ep.peer_zip_leader_speed = zs
                # ego 进场前那一帧（仍在路段）同车道前车
                if j > 0 and not tr.conn[j - 1]:
                    pv_pos = tr.p[j - 1]
                    cand = [(p, sp) for (p, sp, v2) in lane_idx.get(ct._frame_of(tr.t[j - 1], dt), {}).get(tr.lane[j - 1], [])
                            if p > pv_pos and v2 != vid]
                    if cand:
                        lp, ls = min(cand)
                        ep.ego_gap_pre = lp - pv_pos - VEH_LEN
                        ep.ego_leader_speed_pre = ls
                for q in range(j, k + 1):
                    if tr.speed[q] < V_HALT:
                        ep.halt = True
                        break
                ep.persist = ct._persistence(tracks, frames, vid, j, k, key, tr, orig, clen,
                                             road_len, to_edge, to_lane, dt)
                out.append(ep)
            j = k + 1
    return out


def judge_L0(st: ColStats) -> tuple[str, dict]:
    """L0：`persistence` 是不是 `(v_in − peer_speed)/0.8` 的派生量。"""
    share = st.l0_ok / len(st.persists) if st.persists else None
    return ("L0-成立" if (share is not None and share >= L0_SHARE) else "L0-不成立"), {"share": share}


def _diff(a: float | None, b: float | None, signed: bool = False) -> float | None:
    if a is None or b is None:
        return None
    return (b - a) if signed else abs(b - a)


def judge_context(st: ColStats, base: ColStats) -> tuple[str, dict]:
    """L1/L2/L3 → L4（互斥穷尽，按标准化差排序）。"""
    got = {
        "L1": _diff(st.q(st.peer_frames, 0.5), base.q(base.peer_frames, 0.5)) is not None and
              (_diff(st.q(st.peer_frames, 0.5), base.q(base.peer_frames, 0.5)) or 0) >= L1_FRAMES,
        "L1d": _diff(st.q(st.peer_ds, 0.5), base.q(base.peer_ds, 0.5)) is not None and
               (_diff(st.q(st.peer_ds, 0.5), base.q(base.peer_ds, 0.5)) or 0) >= L1_D,
        "L2g": _diff(st.q(st.peer_gaps, 0.5), base.q(base.peer_gaps, 0.5)) is not None and
               (_diff(st.q(st.peer_gaps, 0.5), base.q(base.peer_gaps, 0.5)) or 0) >= L2_GAP,
        "L2s": _diff(st.q(st.peer_leader_speeds, 0.5), base.q(base.peer_leader_speeds, 0.5)) is not None and
               (_diff(st.q(st.peer_leader_speeds, 0.5), base.q(base.peer_leader_speeds, 0.5)) or 0) >= L2_SPEED,
        # L2 的可观测替代：peer 自己的**合流**前车（跨 lane）缺口 —— peer 被前面那辆压着
        "L2z": _diff(st.q(st.peer_zip_gaps, 0.5), base.q(base.peer_zip_gaps, 0.5)) is not None and
               (_diff(st.q(st.peer_zip_gaps, 0.5), base.q(base.peer_zip_gaps, 0.5)) or 0) >= L2_GAP,
        "L2zs": _diff(st.q(st.peer_zip_leader_speeds, 0.5), base.q(base.peer_zip_leader_speeds, 0.5)) is not None and
                (_diff(st.q(st.peer_zip_leader_speeds, 0.5), base.q(base.peer_zip_leader_speeds, 0.5)) or 0) >= L2_SPEED,
        "L3g": _diff(st.q(st.ego_gaps, 0.5), base.q(base.ego_gaps, 0.5)) is not None and
               (_diff(st.q(st.ego_gaps, 0.5), base.q(base.ego_gaps, 0.5)) or 0) >= L3_GAP,
    }
    detail = {
        "peer_frames": (st.q(st.peer_frames, 0.5), base.q(base.peer_frames, 0.5)),
        "peer_d": (st.q(st.peer_ds, 0.5), base.q(base.peer_ds, 0.5)),
        "peer_gap": (st.q(st.peer_gaps, 0.5), base.q(base.peer_gaps, 0.5)),
        "peer_leader_speed": (st.q(st.peer_leader_speeds, 0.5), base.q(base.peer_leader_speeds, 0.5)),
        "peer_zip_gap": (st.q(st.peer_zip_gaps, 0.5), base.q(base.peer_zip_gaps, 0.5)),
        "peer_zip_leader_speed": (st.q(st.peer_zip_leader_speeds, 0.5), base.q(base.peer_zip_leader_speeds, 0.5)),
        "ego_gap": (st.q(st.ego_gaps, 0.5), base.q(base.ego_gaps, 0.5)),
        "hits": [k for k, v in got.items() if v],
    }
    if st.n < MIN_EP or base.n < MIN_EP:
        return "L-样本不足", detail
    if got["L1"] or got["L1d"]:
        main = "L1"
    elif got["L2z"] or got["L2zs"] or got["L2g"] or got["L2s"]:
        main = "L2"
    elif got["L3g"]:
        main = "L3"
    else:
        main = "L4"
    extra = [k for k in got if got[k] and not k.startswith(main)]
    return main + (f"（并:{','.join(extra)}）" if extra else ""), detail


def print_st(st: ColStats) -> None:
    def f(x, w: int = 6, p: int = 2) -> str:
        return "  n/a " if x is None else f"{x:{w}.{p}f}"

    print(f"=== {st.label} ({'ORIG' if st.orig else 'ours'}) ===  episode（有前向 peer）= {st.n}")
    print(f"  v_in p50 = {f(st.q(st.v_ins, 0.5))}   peer 速度 p50 = {f(st.q(st.peer_speeds, 0.5))}"
          f"   peer D p50 = {f(st.q(st.peer_ds, 0.5), 7, 1)}")
    print(f"  peer 已停留帧数 p10/p50/p90 = "
          f"{f(st.q([float(x) for x in st.peer_frames], 0.1), 5, 1)}/"
          f"{f(st.q([float(x) for x in st.peer_frames], 0.5), 5, 1)}/"
          f"{f(st.q([float(x) for x in st.peer_frames], 0.9), 5, 1)}（n={len(st.peer_frames)}）")
    print(f"  peer 的同连接器前车：gap p50 = {f(st.q(st.peer_gaps, 0.5))}"
          f" speed p50 = {f(st.q(st.peer_leader_speeds, 0.5))}（n={len(st.peer_gaps)}）")
    neg = sum(1 for g in st.peer_zip_gaps if g < 0.0)
    print(f"  peer 的**合流**前车：gap p10/p50/p90 = {f(st.q(st.peer_zip_gaps, 0.1))}/"
          f"{f(st.q(st.peer_zip_gaps, 0.5))}/{f(st.q(st.peer_zip_gaps, 0.9))}"
          f"  负值占比 {100.0 * neg / len(st.peer_zip_gaps) if st.peer_zip_gaps else 0:.1f}%"
          f"  前车速度 p50 = {f(st.q(st.peer_zip_leader_speeds, 0.5))}（n={len(st.peer_zip_gaps)}）")
    nz = sum(1 for c in st.peer_ahead_counts if c > 0)
    print(f"  peer 前方有车的比例 = {100.0 * nz / len(st.peer_ahead_counts) if st.peer_ahead_counts else 0:.1f}%"
          f"（{nz}/{len(st.peer_ahead_counts)}）  peer 前方车数 p50/max = "
          f"{f(st.q([float(x) for x in st.peer_ahead_counts], 0.5), 4, 1)}/{max(st.peer_ahead_counts) if st.peer_ahead_counts else 0}"
          f"   该帧合流组总车数 p50/max = {f(st.q([float(x) for x in st.group_counts], 0.5), 4, 1)}/"
          f"{max(st.group_counts) if st.group_counts else 0}")
    ev = sorted(st.entry_frames)
    iv = [b - a for a, b in zip(ev, ev[1:])]
    if iv:
        s10 = sum(1 for x in iv if x <= 10) / len(iv)
        s20 = sum(1 for x in iv if x <= 20) / len(iv)
        print(f"  合流连接器到达节拍：n={len(iv)} 间隔 p10/p50/p90 = {f(st.q([float(x) for x in iv], 0.1), 5, 1)}/"
              f"{f(st.q([float(x) for x in iv], 0.5), 5, 1)}/{f(st.q([float(x) for x in iv], 0.9), 5, 1)} 帧"
              f"   ≤10 帧（1 s）占比 {100.0 * s10:.1f}%   ≤20 帧占比 {100.0 * s20:.1f}%")
    print(f"  ego 进场前同车道前车：gap p50 = {f(st.q(st.ego_gaps, 0.5))}"
          f" speed p50 = {f(st.q(st.ego_leader_speeds, 0.5))}（n={len(st.ego_gaps)}）")
    tag, d = judge_L0(st)
    print(f"  L0 派生量闭合：|pred−persistence| ≤ {L0_TOL} 帧占比 = {f(d['share'], 6, 3)} ⇒ {tag}")


def print_pin(pin: str, tracks: dict, clen: dict, road_len: dict, frames: dict, lane_idx: dict,
              dt: float) -> int:
    vid, _, ts = pin.partition(",")
    tr = tracks.get(vid)
    if tr is None:
        print(f"  [pin] 轨迹里没有车辆 {vid}", file=sys.stderr)
        return 1
    j = onset._index_at(tr, round(float(ts), 3), dt / 2.0)
    if j is None:
        print(f"  [pin] 车辆 {vid} 在该时刻没有样本", file=sys.stderr)
        return 1
    f_now = ct._frame_of(tr.t[j], dt)
    print(f"  [pin] {vid} t={tr.t[j]:.1f} conn={tr.conn[j]} edge={tr.edge[j]} lane={tr.lane[j]} "
          f"pos={tr.p[j]:.3f} speed={tr.speed[j]:.3f}")
    for (v2, k2, d, sp) in sorted(frames.get(f_now, []), key=lambda x: x[2]):
        print(f"    {'self' if v2 == vid else 'peer'} {v2} key={k2} D={d:7.3f} speed={sp:6.3f}")
    for (p, sp, v2) in sorted(lane_idx.get(f_now, {}).get(tr.lane[j], []))[:4]:
        print(f"    lane{tr.lane[j]} {v2} pos={p:8.3f} speed={sp:6.3f}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="进场上下文探针（T-64A）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--col", action="append", default=[], metavar="LABEL=CSV")
    ap.add_argument("--net", default="runs/highM_decoded.xml")
    ap.add_argument("--pin", default=None, help="单点：vid,t（配合单列）")
    args = ap.parse_args(argv)
    if not args.col:
        ap.error("至少给一个 --col LABEL=CSV")
    road_len = onset.road_lengths_from_net(args.net)
    if not road_len:
        print(f"[warn] 读不到路网 {args.net} ⇒ 用内置折线长表", file=sys.stderr)
        road_len = dict(onset.ROAD_LEN)

    cols: list[ColStats] = []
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
        frames = ct.build_frames(tracks, orig, clen, road_len, dt)
        lane_idx = _lane_index(tracks, road_len, dt)
        st = ColStats(label, orig)
        for ep in episodes_ctx(tracks, orig, clen, road_len, frames, lane_idx, dt):
            st.add(ep)
        # 到达节拍：全列所有合流连接器进场帧（不限「有前向 peer」的子集）
        for vid, tr in tracks.items():
            prev_on = False
            for j in range(len(tr.t)):
                on = tr.conn[j] and (tr.fedge[j], tr.flane[j]) in MergeKeys
                if on and not prev_on:
                    st.entry_frames.append(ct._frame_of(tr.t[j], dt))
                prev_on = on
        print_st(st)
        if args.pin:
            return print_pin(args.pin, tracks, clen, road_len, frames, lane_idx, dt)
        cols.append(st)

    if len(cols) < 2:
        return 0
    base = next((c for c in cols if c.orig), cols[0])
    for st in cols:
        if st is base:
            continue
        print(f"\n--- {st.label} vs {base.label} ---")
        tag, d = judge_context(st, base)
        for k, (a, b) in ((k, v) for k, v in d.items() if isinstance(v, tuple)):
            print(f"    {k:18s} 我们 = {a if a is None else round(a, 2)}   ORIG = {b if b is None else round(b, 2)}")
        print(f"    命中项：{d['hits'] or '无'}")
        print(f"    ⇒ **{tag}**")
    return 0


if __name__ == "__main__":
    sys.exit(main())
