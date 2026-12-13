#!/usr/bin/env python
"""匝道承载（H15-A）成因探针：匝道排队被「什么」挡住的三分类归因（只读）。

问题：edge5（匝道）**帧均车数 3.85 vs 2.22（1.73×）、均速 8.42 vs 15.43 m/s（0.55×）** 是批次 51A
逐边表里最大的一处偏差。但匝道是**固定长度路段**（`road_len(5) ≈ 150 m`），Little 定律
`L = λ·W` 两侧都自洽（`3.85/782·3600 = 17.72 s` vs `150/8.42 = 17.82 s`）⇒ 车数 1.73× **完全由
速度 0.55× 解释**，需求侧也已排除（流量 782 vs 829 veh/h，差 −5.7%）。
⇒ 要问的不是「匝道能装多少车」，而是 **「匝道车为什么排队」**。本探针把排队帧按「首车被什么挡住」
分成三类，为下一票指明方向。**纯只读**：不改 `src/**`、不加开关、不调参。

判据与操作定义（**预注册**，见 `.scratch/batch52-ramp-capacity/spec.md` §3）
-----------------------------------------------------------------------------
- **匝道走廊（corridor）** = edge5 路段样本（`pos ≥ 0`）+ 该匝道的出口连接器样本（`5→1`）。
  走廊坐标 `u`：路段上 `u = pos`；连接器上 `u = road_len(5) + 进度`
  （原版 `is_transfer=1` 时 `position` 就是**进度（正）**；本实现 `pos < 0`，
  进度 `= conn_len + pos`，两侧同口径，见 `AGENTS.md` §3.4）。
- **匝道排队帧** = 帧内走廊车辆数 `≥ 2`，且**队尾**（`u` 最小者）速度 `< 0.5 m/s`。
- **排队首车** = 该帧走廊上**速度 `< 0.5` 的车中 `u` 最大者**（最靠前的那辆停住的车）。
- **三分类（互斥，按序判定，先命中先归类）**：
  1. `H-A 下游反压`：首车在走廊末段（`u > road_len + conn_len − 30`）∧ edge2-lane3 有车
     ∧ 该帧 edge2-lane3 尾部（`pos` 最小者）速度 `< 6 m/s`；
  2. `H-B 局部`：首车前方 30 m 内**没有任何车**（走廊内前车距 `> 30 m` 或无前车）
     ⇒ 它不是被前车压住的，是自己的加速/坡度/入场问题；
  3. `其余（队内传播）`：以上都不满足（前方 30 m 内有车，但既不在走廊末段也不是下游慢）。

**Gate 0（写死）**：`H-A ≥ 60%` ⇒ 判下游反压；`H-B ≥ 60%` ⇒ 判局部；两者都 `< 60%` ⇒ 判分散/无法判定。
排队帧 `< 100` ⇒ 样本不足，判「无法判定」并如实报帧数。
**Gate 里不含任何 `1 − 我们/原版` 形式的指数**（批次 51 的循环论证教训）——三项全是归属占比。

辅助证据（不作判据，只用于交叉检查结论方向）
----------------------------------------------
1. 匝道速度按位置分带（5 段 × 30 m）：慢在入口段偏向 H-B，慢在出口段偏向 H-A；
2. 排队帧 vs 非排队帧上 edge2-lane3 尾部速度之差（耦合强度描述）；
3. 单车间走廊停留时长分位（验证 Little 定律那条等价关系）。

Q6 入场段亏空：行为差 vs 间隙分布差（批次 53；判据见 spec §3）
----------------------------------------------------------------
按**入场首帧的净距**分箱（10–15 / 15–20 / 20–30 / ≥30 m；无前车记 999），箱内比较
`v_entry`（首帧速度）与 `v_30`（到 `u∈[28,32)` 时的速度）。预注册判据：
- 可比箱（两侧首帧样本都 ≥30）中**全部**满足 `|Δv_entry| < 1.0 m/s` ⇒ **H-B 分布差**；
- **≥ 半数**满足 `|Δv_entry| ≥ 1.0 m/s` 且方向一致（我们全更低）⇒ **H-A 行为差**；
- 可比箱 < 2 ⇒ 样本不足；其余 ⇒ 混合/无法判定。
`1.0 m/s` 是**分辨率下限**（采样 0.1 s、速度两位小数），不是显著性阈值。
⚠ 批次 52 的教训：预注册前必须先在现有轨迹上打谓词命中率——本节判据用的「入场首帧」谓词命中率
两侧 100%（652 / 691 车），「自由车（前方 30 m 无车）」24.8% / 52.8%，均非零；而「停驶队列」谓词
两侧恒 0，**已禁用**。

用法
----
    python tools/ramp_capacity_probe.py runs/b37_stopped_hold.csv:B37 runs/orig_sock_highM/traj.csv:ORIG

`path:label` 可重复传；**第 1 个 = 本实现、第 2 个 = 原版**（`[gate0]` 只比较这两者，其余只出明细）。
退出码：`0` 跑通 / `1` 轨迹为空 / `2` 文件读不到 / `3` 表头缺必需列或布局无法判定。
⚠ **输入必须是完整轨迹**（从 t≈0 跑到结束）：`conn_len` 与 `road_len` 从数据反推，
切片/合成 dump 会让走廊坐标偏移，本工具对此打 `[warn]`（不改退出码）。
"""

from __future__ import annotations

import argparse
import os
import sys
from collections import defaultdict

from flow_compare import load

__all__ = ["analyse", "report", "gate0", "main"]

REQUIRED_COLS = ("sim_time", "vehicle_id", "x", "y", "speed", "lane", "edge")
POS_COLS = ("pos", "position")
EXTRA_COLS = ("pos", "position", "is_transfer")
T0, T1 = 600.0, 3600.0  # s，与批次 51 探针同窗口（可对表）
DT = 0.1  # s，采样间隔
RAMP_EDGE = 5
MERGE_EDGE, MERGE_LANE = 2, 3  # 匝道汇入的**下游**车道（5→2 的 lane3）
HALT_SPEED = 0.5  # m/s，排队判定阈值（spec §3.1）
DOWN_SLOW = 6.0  # m/s，下游「慢」的阈值（spec §3.2 H-A 判据③）
END_WINDOW = 30.0  # m，走廊末段长度（H-A 判据①）
CLEAR_AHEAD = 30.0  # m，前方净空（H-B 判据）
CAR_LEN = 5.0  # m
MIN_QUEUE_FRAMES = 100  # 样本地板（spec §3.3）
GATE_SHARE = 0.60  # Gate 0 的占比阈值（spec §3.3）
BAND_M = 30.0  # m，速度分带宽度
N_BANDS = 5
CONN_RATIO_TOL = 1.05
ENTRY_EDGE = 30.0  # m，入场段长度（首帧判据 u <= 此值）
ENTRY_BUCKETS = ((10.0, 15.0), (15.0, 20.0), (20.0, 30.0), (30.0, 999.0))
GAP2D_BUCKETS = ((5.0, 10.0), (10.0, 15.0), (15.0, 20.0), (20.0, 30.0), (30.0, 1e9))
VLEAD_BUCKETS = ((0.0, 3.0), (3.0, 6.0), (6.0, 9.0), (9.0, 1e9))
MIN_CELL_2D = 15  # 2-D 格可比地板（spec §7.1）
NO_LEADER = 999.0  # m，无前车的哨兵（必落到最后一个箱）
V30_LO, V30_HI = 28.0, 32.0  # m，`v_30` 的取样窗
MIN_BUCKET_N = 30  # 箱可比样本地板（spec §3.1）
BEHAV_DV = 1.0  # m/s，行为差的判定阈值（spec §3.3：分辨率下限，不许事后调）


def _q(vals: list[float], q: float) -> float | None:
    """最近秩分位；空列表返回 `None`。"""
    if not vals:
        return None
    s = sorted(vals)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))) )]


def _share(a: int, b: int) -> float | None:
    """`a/b`；分母为 0 返回 `None`。"""
    return a / b if b else None


def _fmt(v: float | None, digits: int = 2, unit: str = "") -> str:
    """数值格式化；`None` → `n/a`。"""
    return "n/a" if v is None else f"{v:.{digits}f}{unit}"


def _pct(v: float | None, digits: int = 1) -> str:
    """比例 → 百分比文本；`None` → `n/a`。"""
    return "n/a" if v is None else f"{100.0 * v:.{digits}f}%"


def _split_row(r: tuple, orig_layout: bool) -> tuple:
    """拆一行成 `(t, vid, speed, lane, edge, raw_pos, is_conn)`（口径同批次 51 探针）。"""
    t, vid, _x, _y, sp, lane, edge, pos, position, tr = r
    is_conn = (tr == 1.0) if tr is not None else (pos is not None and pos < 0.0)
    raw = (position if position is not None else 0.0) if orig_layout else \
          (pos if pos is not None else 0.0)
    return t, vid, sp, int(lane), int(edge), raw, is_conn


def _corridor_geom(rows: list[tuple], orig_layout: bool) -> tuple[float, float, list[str]]:
    """反推 `road_len(5)` 与匝道出口连接器长度，并做完整性守卫。"""
    warn: list[str] = []
    ramp_len = 0.0
    conn_len = 0.0
    last_road: dict[str, tuple[int, int]] = {}
    conn_keys: dict[tuple[int, int], float] = {}
    for r in rows:
        _t, vid, _sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
        if is_conn:
            fe, fl = (edge, lane) if orig_layout else last_road.get(vid, (edge, lane))
            conn_keys[(fe, fl)] = max(conn_keys.get((fe, fl), 0.0), abs(raw))
        else:
            last_road[vid] = (edge, lane)
            if edge == RAMP_EDGE and raw >= 0.0:
                ramp_len = max(ramp_len, raw)
    conn_len = conn_keys.get((5, 1), 0.0)
    if ramp_len <= 0.0:
        warn.append("road_len(5)=0：匝道上没有带非负位置的样本（输入疑似截断/合成）")
    if conn_len <= 0.0:
        warn.append("conn_len(5->1)=0：匝道出口连接器上没有带进度的样本（输入疑似截断/合成）")
    for (fe, fl), v in sorted(conn_keys.items()):
        if fe == RAMP_EDGE and fl != 1:
            warn.append(f"conn_len({fe}->{fl})：匝道只应有一条出口连接器（5->1），"
                        f"出现其它 from_lane ⇒ from_lane 回推被污染")
        if v <= 0.0:
            warn.append(f"conn_len({fe}->{fl})=0.0：该连接器无带进度的样本")
    return ramp_len, conn_len, warn


def analyse(rows: list[tuple]) -> dict:
    """把一份轨迹 dump 拆成「匝道排队成因」所需的统计（口径见模块 docstring）。"""
    if not rows:
        return {"error": "empty trajectory (no parsable rows)"}
    orig_layout = any(r[8] is not None for r in rows[:2000])
    ramp_len, conn_len, warn = _corridor_geom(rows, orig_layout)
    corridor_len = ramp_len + conn_len

    by_t: dict[float, list[tuple]] = defaultdict(list)
    for r in rows:
        by_t[round(r[0], 1)].append(r)
    times = sorted(t for t in by_t if T0 <= t <= T1)

    # 每车第一次进入 edge5（用于停留时长）：先扫一遍窗口内所有帧
    first_ramp: dict[str, float] = {}
    last_corr: dict[str, float] = {}
    ramp_first_pos: dict[str, tuple[float, float]] = {}

    q_frames = 0
    cls = {"down": 0, "local": 0, "intra": 0}
    last_road: dict[str, tuple[int, int]] = {}
    head_u: list[float] = []
    q_len: list[int] = []
    band_v: dict[int, list[float]] = defaultdict(list)
    down_tail_v: list[float] = []
    free_tail_v: list[float] = []
    e2l3_tail_all: list[float] = []
    e2l3_n: list[int] = []
    ramp_speed_all: list[float] = []
    corridor_n: list[int] = []
    # Q6：入场首帧的间隙/速度 + 到 30 m 时的速度（同一批车）
    entry_gap: dict[str, float] = {}
    entry_v: dict[str, float] = {}
    entry_vlead: dict[str, float] = {}
    v30: dict[str, list[float]] = defaultdict(list)
    free_frames = 0
    veh_frames = 0
    # 每车**全轨迹首帧**：用来判定「入场 = 源头投放」还是「从上游驶入」
    first_edge: dict[str, tuple] = {}
    for r in rows:
        _t, vid, sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
        if vid not in first_edge:
            first_edge[vid] = (is_conn, edge, raw, sp)

    for t in times:
        ramp: list[tuple[float, float, str]] = []   # (u, speed, vid) —— 走廊内
        e2l3: list[tuple[float, float]] = []        # edge2-lane3 (pos, speed)
        for r in by_t[t]:
            _t, vid, sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
            if is_conn:
                # 该连接器属于匝道出口 ⇔ 原版记上游 edge=5；本实现记**下游** (2, 3)
                # （匝道汇入 edge2 的 lane3，实测 33,428 行；不是 (2,1)）。本实现里 (2,3) 的连接器
                # 只有匝道这一条，但仍用「上一路段」兜底判定，避免将来新增连接器时静默串味。
                if orig_layout:
                    if edge != RAMP_EDGE:
                        continue
                    u = ramp_len + raw
                else:
                    if (edge != MERGE_EDGE or lane != MERGE_LANE
                            or last_road.get(vid) != (RAMP_EDGE, 1)):
                        continue
                    u = ramp_len + (conn_len + raw)
                if sp is None:
                    continue
                ramp.append((u, sp, vid))
                last_corr[vid] = max(last_corr.get(vid, 0.0), u)
                continue
            if raw < 0.0 or sp is None:
                continue
            last_road[vid] = (edge, lane)
            if edge == RAMP_EDGE:
                ramp.append((raw, sp, vid))
                last_corr[vid] = max(last_corr.get(vid, 0.0), raw)
                if vid not in first_ramp:
                    first_ramp[vid] = t
                ramp_speed_all.append(sp)
                band = min(N_BANDS - 1, max(0, int(raw // BAND_M)))
                band_v[band].append(sp)
            elif edge == MERGE_EDGE and lane == MERGE_LANE:
                e2l3.append((raw, sp))

        if not ramp:
            continue
        corridor_n.append(len(ramp))
        # Q6：入场首帧的间隙与速度 + 到 30 m 时速度（同一批车）
        ramp.sort(key=lambda z: z[0])
        for i, (u, sp, vid) in enumerate(ramp):
            veh_frames += 1
            gap_lead = (ramp[i + 1][0] - u - CAR_LEN) if i + 1 < len(ramp) else NO_LEADER
            if gap_lead > ENTRY_EDGE:
                free_frames += 1
            if vid not in entry_gap and u <= ENTRY_EDGE:
                entry_gap[vid] = min(gap_lead, NO_LEADER)
                entry_v[vid] = sp
                entry_vlead[vid] = ramp[i + 1][1] if i + 1 < len(ramp) else -1.0
            if vid in entry_gap and V30_LO <= u < V30_HI:
                v30[vid].append(sp)
        tail = min(ramp, key=lambda z: z[0])
        if len(e2l3) >= 2:
            e2l3_tail = min(e2l3, key=lambda z: z[0])[1]
            e2l3_tail_all.append(e2l3_tail)
            e2l3_n.append(len(e2l3))
        # 排队帧：走廊 ≥2 车 ∧ 队尾 < 0.5 m/s
        if len(ramp) < 2 or tail[1] >= HALT_SPEED:
            continue
        q_frames += 1
        q_len.append(len(ramp))
        stopped = [z for z in ramp if z[1] < HALT_SPEED]
        head = max(stopped, key=lambda z: z[0])
        head_u.append(head[0])
        ahead = [z[0] - head[0] - CAR_LEN for z in ramp if z[0] > head[0]]
        gap_ahead = min(ahead) if ahead else float("inf")
        e2_tail = min(e2l3, key=lambda z: z[0])[1] if e2l3 else None
        if (head[0] > corridor_len - END_WINDOW and e2_tail is not None
                and e2_tail < DOWN_SLOW):
            cls["down"] += 1
            down_tail_v.append(e2_tail)
        elif gap_ahead > CLEAR_AHEAD:
            cls["local"] += 1
        else:
            cls["intra"] += 1
        if e2_tail is not None:
            free_tail_v.append(e2_tail)

    # 单车间走廊停留时长 = 首次进入 edge5 → 首次落到 edge2（下游）的时间
    first_e2: dict[str, float] = {}
    for t in times:
        for r in by_t[t]:
            _t, vid, _sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
            if is_conn or raw < 0.0:
                continue
            if edge == MERGE_EDGE and vid in first_ramp and vid not in first_e2:
                first_e2[vid] = t
    dwell = sorted(first_e2[v] - first_ramp[v] for v in first_e2
                   if first_ramp[v] >= T0 and first_e2[v] <= T1)
    n_q = q_frames
    return {
        "span_s": (rows[0][0], rows[-1][0]), "n_rows": len(rows),
        "n_frames": len(times), "orig_layout": orig_layout,
        "geom": {"ramp_len": ramp_len, "conn_len": conn_len, "corridor_len": corridor_len},
        "q": {"frames": n_q, "len_p50": _q([float(x) for x in q_len], 0.50),
              "len_p95": _q([float(x) for x in q_len], 0.95),
              "len_max": float(max(q_len)) if q_len else None,
              "all_frames": len(corridor_n),
              "corridor_p50": _q([float(x) for x in corridor_n], 0.50),
              "corridor_mean": (sum(corridor_n) / len(corridor_n) if corridor_n else None),
              "corridor_max": float(max(corridor_n)) if corridor_n else None,
              "head_u_p50": _q(head_u, 0.50),
              "head_u_share_end": _share(sum(1 for u in head_u if u > corridor_len - END_WINDOW),
                                         len(head_u))},
        "cls": {"down": cls["down"], "local": cls["local"], "intra": cls["intra"],
                "down_share": _share(cls["down"], n_q),
                "local_share": _share(cls["local"], n_q),
                "intra_share": _share(cls["intra"], n_q)},
        "coupling": {"down_tail_p50": _q(down_tail_v, 0.50),
                     "queue_tail_p50": _q(free_tail_v, 0.50),
                     "e2l3_tail_p50": _q(e2l3_tail_all, 0.50),
                     "e2l3_n_p50": _q([float(x) for x in e2l3_n], 0.50)},
        "ramp": {"speed_mean": (sum(ramp_speed_all) / len(ramp_speed_all)
                                if ramp_speed_all else None),
                 "samples": len(ramp_speed_all),
                 "band": {b: {"n": len(v), "v": (sum(v) / len(v) if v else None)}
                          for b, v in sorted(band_v.items())}},
        "dwell": {"n": len(dwell), "p50": _q(dwell, 0.50), "p90": _q(dwell, 0.90),
                  "p99": _q(dwell, 0.99),
                  "mean": (sum(dwell) / len(dwell) if dwell else None)},
        "entry": {"n_veh": len(entry_gap),
                  "gap_p50": _q([entry_gap[v] for v in entry_gap if entry_gap[v] < NO_LEADER], 0.50),
                  "gap_p50_all": _q([entry_gap[v] for v in entry_gap], 0.50),
                  "v_p50": _q([entry_v[v] for v in entry_v], 0.50),
                  "v_mean": (sum(entry_v.values()) / len(entry_v) if entry_v else None),
                  "free_share": _share(free_frames, veh_frames),
                  "buckets": _entry_buckets(entry_gap, entry_v, v30),
                  "cells2d": _entry_cells2d(entry_gap, entry_v, entry_vlead),
                  **_spawn_stats(entry_gap, first_edge)},
        "warnings": warn,
    }


def _entry_cells2d(entry_gap: dict[str, float], entry_v: dict[str, float],
                   entry_vlead: dict[str, float]) -> dict[str, dict]:
    """**2-D** 分箱：`(间隙箱 × 前车速度箱)` 上的入场初速。

    为什么需要二维：原版 `calculateSafeInitSpeed` 的初速是 `(间隙, 前车速度)` 的**二元函数**
    （`VehicleManagement.java:341-380`），只控间隙等于没控变量 —— 同一间隙下前车更慢本来就会
    算出更低的初速。批次 53 的 1-D 对照因此把「前车速度差」误判成了「行为差」。
    """
    out: dict[str, dict] = {}
    for glo, ghi in GAP2D_BUCKETS:
        # 「无前车」单独一格：不能因为前车速度取不到就静默丢掉这批样本
        vals = [entry_v[v] for v, g in entry_gap.items()
                if glo <= g < ghi and entry_vlead.get(v, -1.0) < 0.0]
        out[f"g{glo:g}-{'inf' if ghi > 1e8 else f'{ghi:g}'}|无前车"] = {
            "n": len(vals), "v": (sum(vals) / len(vals) if vals else None)}
        for vlo, vhi in VLEAD_BUCKETS:
            vals = [entry_v[v] for v, g in entry_gap.items()
                    if glo <= g < ghi and v in entry_vlead
                    and vlo <= entry_vlead[v] < vhi]
            key = f"g{glo:g}-{'inf' if ghi > 1e8 else f'{ghi:g}'}|v{vlo:g}-{'inf' if vhi > 1e8 else f'{vhi:g}'}"
            out[key] = {"n": len(vals),
                        "v": (sum(vals) / len(vals) if vals else None)}
    return out


def _spawn_stats(entry_gap: dict[str, float], first_edge: dict[str, tuple]) -> dict:
    """入场车里有几成是**源头投放**（全轨迹首帧就在匝道段上，非连接器行）。

    这条决定下一票问「投放初速」还是问「上游驶入」——两者是完全不同的代码路径。
    """
    spawn_v, through = [], 0
    for vid in entry_gap:
        fe = first_edge.get(vid)
        if fe is None:
            continue
        is_conn, edge, raw, sp = fe
        if not is_conn and edge == RAMP_EDGE and isinstance(raw, float) and raw >= 0.0:
            if isinstance(sp, float):
                spawn_v.append(sp)
        else:
            through += 1
    n = len(spawn_v) + through
    return {"spawn_n": len(spawn_v), "through_n": through,
            "spawn_share": _share(len(spawn_v), n),
            "spawn_v_mean": (sum(spawn_v) / len(spawn_v) if spawn_v else None),
            "spawn_v_p50": _q(spawn_v, 0.50)}


def _entry_buckets(entry_gap: dict[str, float], entry_v: dict[str, float],
                   v30: dict[str, list[float]]) -> dict[str, dict]:
    """把入场首帧按净距分箱，给出每箱的 `v_entry` 与 `v_30`（Q6，spec §3.1）。"""
    out: dict[str, dict] = {}
    for lo, hi in ENTRY_BUCKETS:
        vs = [entry_v[v] for v, g in entry_gap.items() if lo <= g < hi]
        s30 = [sum(v30[v]) / len(v30[v]) for v, g in entry_gap.items()
               if lo <= g < hi and v30[v]]
        key = f"{lo:g}-{'inf' if hi >= NO_LEADER else f'{hi:g}'}"
        out[key] = {"n": len(vs),
                    "v_entry": (sum(vs) / len(vs) if vs else None),
                    "n30": len(s30),
                    "v_30": (sum(s30) / len(s30) if s30 else None)}
    return out


def gate_entry2d(ours: dict, orig: dict) -> dict:
    """2-D 对照的 Gate（spec §7.2）：同 (间隙, 前车速度) 下我们是否仍更慢。"""
    co, cr = ours["entry"]["cells2d"], orig["entry"]["cells2d"]
    rows: list[dict] = []
    for key in co:
        o, r = co[key], cr.get(key, {"n": 0, "v": None})
        delta = None
        if o["v"] is not None and r["v"] is not None:
            delta = o["v"] - r["v"]
        rows.append({"key": key, "n_ours": o["n"], "n_orig": r["n"],
                     "v_ours": o["v"], "v_orig": r["v"], "delta": delta,
                     "comparable": o["n"] >= MIN_CELL_2D and r["n"] >= MIN_CELL_2D})
    comp = [x for x in rows if x["comparable"] and x["delta"] is not None]
    big = [x for x in comp if x["delta"] <= -BEHAV_DV]
    within = [x for x in comp if abs(x["delta"]) < BEHAV_DV]
    if len(comp) < 2:
        verdict, which = f"样本不足（可比格 {len(comp)} < 2）⇒ 不推进", "样本不足"
    elif len(big) * 2 >= len(comp):
        verdict = "H-公式/行为：同 (间隙, 前车速度) 下我们仍更慢 ⇒ 下一票进 src 查公式本体"
        which = "H-公式"
    elif len(within) == len(comp):
        verdict = ("H-平衡态：初速差完全由前车速度/间隙构成解释 ⇒ 匝道是全网速度水平的下游投影，"
                   "本方向收口，下一批转边内速度水平")
        which = "H-平衡态"
    else:
        verdict = "混合 ⇒ 如实报每格，方向不推进（例外格单独登记，不当机制）"
        which = "混合"
    return {"which": which, "verdict": verdict, "rows": rows,
            "n_comparable": len(comp), "n_big": len(big), "n_within": len(within)}


def gate_entry(ours: dict, orig: dict) -> dict:
    """按预注册判据算 Q6 的 Gate（spec §3）：行为差 vs 间隙分布差。"""
    bo, br = ours["entry"]["buckets"], orig["entry"]["buckets"]
    rows: list[dict] = []
    for key in bo:
        o, r = bo[key], br[key]
        delta = None
        if o["v_entry"] is not None and r["v_entry"] is not None:
            delta = o["v_entry"] - r["v_entry"]
        rows.append({"key": key, "n_ours": o["n"], "n_orig": r["n"],
                     "v_ours": o["v_entry"], "v_orig": r["v_entry"], "delta": delta,
                     "comparable": o["n"] >= MIN_BUCKET_N and r["n"] >= MIN_BUCKET_N,
                     "v30_ours": o["v_30"], "v30_orig": r["v_30"]})
    comp = [x for x in rows if x["comparable"] and x["delta"] is not None]
    if len(comp) < 2:
        verdict = f"样本不足（可比箱 {len(comp)} < 2）⇒ 不推进"
        which = "样本不足"
    else:
        big = [x for x in comp if x["delta"] <= -BEHAV_DV]      # 我们更低且超阈值
        small = [x for x in comp if abs(x["delta"]) < BEHAV_DV]
        if len(small) == len(comp):
            verdict = ("分布差（H-B）：同间隙下两侧速度一致 ⇒ 亏空由入场间隙更小造成；"
                       "下一票必须自带外生锚，否则与 Little 循环")
            which = "H-B"
        elif len(big) * 2 >= len(comp):
            verdict = "行为差（H-A）：同间隙下我们更慢 ⇒ 下一票转同间隙下的跟驰/加速"
            which = "H-A"
        else:
            verdict = "混合/无法判定 ⇒ 如实报每箱数字，方向不推进（登记 TD-131）"
            which = "混合"
    return {"which": which, "verdict": verdict, "rows": rows,
            "n_comparable": len(comp),
            "n_big": len([x for x in comp if x["delta"] is not None and x["delta"] <= -BEHAV_DV])}


def gate0(ours: dict, orig: dict) -> dict:
    """按预注册判据算 Gate 0（spec §3.3）：三分类占比 + 样本地板 + 结论。"""
    c = ours["cls"]
    down, local = c["down_share"] or 0.0, c["local_share"] or 0.0
    if ours["q"]["frames"] < MIN_QUEUE_FRAMES:
        verdict = (f"无法判定（排队帧 {ours['q']['frames']} < {MIN_QUEUE_FRAMES}，样本不足）")
        which = "样本不足"
    elif down >= GATE_SHARE:
        verdict = "下游反压（H-A）：匝道排队由 edge2-lane3 的慢车制造 ⇒ 下一票转向下游通行条件"
        which = "H-A"
    elif local >= GATE_SHARE:
        verdict = "局部（H-B）：首车前方无车 ⇒ 下一票转向入场/加速/坡度"
        which = "H-B"
    else:
        verdict = "分散/无法判定 ⇒ 本方向收口进 TECH_DEBT，不硬凑归因"
        which = "分散"
    return {"which": which, "down": down, "local": local, "intra": c["intra_share"],
            "frames": ours["q"]["frames"], "verdict": verdict}


def report(label: str, st: dict) -> None:
    """打印一个生产者的匝道诊断明细与一行可复制的 `[label]` 摘要。"""
    g, q, c, cp, rp, dw = (st["geom"], st["q"], st["cls"], st["coupling"],
                           st["ramp"], st["dwell"])
    print(f"=== {label} ===")
    print(f"  span {st['span_s'][0]:g}..{st['span_s'][1]:g}s  rows={st['n_rows']}"
          f"  frames={st['n_frames']}  layout={'原版 socket' if st['orig_layout'] else '本实现'}")
    print(f"  反推几何: road_len(5)={g['ramp_len']:.3f} m  conn_len(5->1)={g['conn_len']:.4f} m"
          f"  走廊={g['corridor_len']:.3f} m")
    for w in st["warnings"]:
        print(f"  [warn] {w}")
    print("Q1 匝道排队规模（窗口 600–3600 s）")
    print(f"  排队帧={q['frames']} / 有匝道车的帧={q['all_frames']} ({_pct(_share(q['frames'], q['all_frames']))})"
          f"   排队长度 p50/p95/max={_fmt(q['len_p50'])}/{_fmt(q['len_p95'])}/{_fmt(q['len_max'])} 辆"
          f"   走廊车数 mean/p50/max={_fmt(q['corridor_mean'])}/{_fmt(q['corridor_p50'])}/"
          f"{_fmt(q['corridor_max'])}")
    print("Q2 排队首车归属（三分类，预注册）")
    print(f"  H-A 下游反压={c['down']} ({_pct(c['down_share'])})   "
          f"H-B 局部={c['local']} ({_pct(c['local_share'])})   "
          f"其余队内={c['intra']} ({_pct(c['intra_share'])})")
    print(f"  首车走廊坐标 p50={_fmt(q['head_u_p50'])} m"
          f"   位于末段 {END_WINDOW:g} m 内占比={_pct(q['head_u_share_end'])}")
    print("Q3 下游耦合（描述，不作判据）")
    print(f"  排队帧上 edge2-lane3 尾部速度 p50={_fmt(cp['down_tail_p50'])} m/s"
          f"   排队帧全体 p50={_fmt(cp['queue_tail_p50'])} m/s"
          f"   全部帧 p50={_fmt(cp['e2l3_tail_p50'])} m/s"
          f"   edge2-lane3 车数 p50={_fmt(cp['e2l3_n_p50'])}")
    print("Q4 匝道速度位置剖面（描述）")
    print(f"  匝道均速={_fmt(rp['speed_mean'])} m/s  样本={rp['samples']}")
    for b in sorted(rp["band"]):
        lo = b * BAND_M
        hi = min((b + 1) * BAND_M, g["ramp_len"])
        print(f"    {lo:5.0f}-{hi:5.0f} m: n={rp['band'][b]['n']:7d}"
              f"  均速={_fmt(rp['band'][b]['v'])} m/s")
    print("Q5 单车间走廊停留时长（验证 Little 定律）")
    print(f"  n={dw['n']}  mean={_fmt(dw['mean'])} s  p50={_fmt(dw['p50'])} s"
          f"  p90={_fmt(dw['p90'])} s  p99={_fmt(dw['p99'])} s")
    en = st["entry"]
    print("Q6 入场段（批次 53）：入场首帧的间隙/速度，按间隙分箱")
    print(f"  入场车 n={en['n_veh']}  首帧净距 p50={_fmt(en['gap_p50'])} m（只算有前车的）"
          f" / {_fmt(en['gap_p50_all'])} m（无前车记 {NO_LEADER:g}）"
          f"   首帧速度 mean={_fmt(en['v_mean'])} p50={_fmt(en['v_p50'])} m/s"
          f"   自由车（前方 >{ENTRY_EDGE:g} m 无车）占比={_pct(en['free_share'])}")
    print(f"  入场车来源：源头投放 {en['spawn_n']}（{_pct(en['spawn_share'])}）"
          f" / 从上游驶入 {en['through_n']}   投放首速 mean={_fmt(en['spawn_v_mean'])}"
          f" p50={_fmt(en['spawn_v_p50'])} m/s")
    print(f"  {'间隙箱':>10s} {'n':>6s} {'v_entry':>8s} {'v_30':>8s} {'n30':>6s}")
    for key, b in en["buckets"].items():
        print(f"  {key:>10s} {b['n']:6d} {_fmt(b['v_entry']):>8s} {_fmt(b['v_30']):>8s}"
              f" {b['n30']:6d}")
    print(f"  [{label}] ramp_v={_fmt(rp['speed_mean'])} q_frames={q['frames']}"
          f" down={_pct(c['down_share'])} local={_pct(c['local_share'])}"
          f" dwell_p50={_fmt(dw['p50'])}")


def _split_arg(arg: str) -> tuple[str, str]:
    """把 `path:label` 拆成 `(path, label)`；整串是存在的路径时优先（评审 S6）。"""
    if os.path.exists(arg):
        return arg, ""
    path, sep, label = arg.rpartition(":")
    if sep and path and label and not label.lower().endswith((".csv", ".txt")):
        return path, label
    return arg, ""


def _header(path: str) -> list[str]:
    """读 CSV 首行表头（缺列检查用；空文件返回空列表）。"""
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        return [c.strip() for c in fh.readline().split(",") if c.strip()]


def main(argv: list[str] | None = None) -> int:
    """命令行入口；返回退出码（0 跑通 / 1 空轨迹 / 2 读不到 / 3 缺列或布局不明）。"""
    ap = argparse.ArgumentParser(
        description="匝道承载成因探针（只读，两侧同口径并排）",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("csvs", nargs="+", metavar="path[:label]",
                    help="轨迹 CSV，可多次传入（第 1 个=本实现、第 2 个=原版，供 [gate0]）")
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
            print(f"{label}: {path} 表头缺必需列 {missing}（现有列={head}）；"
                  f"空文件也会落到这里", file=sys.stderr)
            return 3
        pos_cols = [c for c in POS_COLS if c in head]
        if not pos_cols:
            print(f"{label}: {path} 表头缺位置列（`pos` 或 `position` 至少其一；"
                  f"现有列={head}）", file=sys.stderr)
            return 3
        if len(pos_cols) > 1:
            print(f"{label}: {path} 表头同时有 {pos_cols}，无法判定布局；只传其中一种",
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
        gt = gate0(ours, orig)
        print("=== 匝道承载并排（本实现 vs 原版，同口径）===")
        tbl = [
            ("匝道均速 m/s", _fmt(ours["ramp"]["speed_mean"]),
             _fmt(orig["ramp"]["speed_mean"]), "-"),
            ("走廊车数 p50", _fmt(ours["q"]["corridor_p50"]),
             _fmt(orig["q"]["corridor_p50"]), "-"),
            ("排队帧", f"{ours['q']['frames']}", f"{orig['q']['frames']}", "-"),
            ("排队长度 p50", _fmt(ours["q"]["len_p50"]), _fmt(orig["q"]["len_p50"]), "-"),
            ("H-A 下游反压", _pct(ours["cls"]["down_share"]),
             _pct(orig["cls"]["down_share"]), "-"),
            ("H-B 局部", _pct(ours["cls"]["local_share"]),
             _pct(orig["cls"]["local_share"]), "-"),
            ("其余队内", _pct(ours["cls"]["intra_share"]),
             _pct(orig["cls"]["intra_share"]), "-"),
            ("edge2-lane3 尾速 p50", _fmt(ours["coupling"]["e2l3_tail_p50"]),
             _fmt(orig["coupling"]["e2l3_tail_p50"]), "-"),
            ("走廊停留 p50 s", _fmt(ours["dwell"]["p50"]), _fmt(orig["dwell"]["p50"]), "-"),
        ]
        w = max(len(r[0]) for r in tbl)
        head = f"{'metric':{w}s} {stats[0][0]:>12s} {stats[1][0]:>12s} {'note':>8s}"
        print(head)
        print("-" * len(head))
        for name, a, b, note in tbl:
            print(f"{name:{w}s} {a:>12s} {b:>12s} {note:>8s}")
        print(f"[gate0] H-A={_pct(gt['down'])} (>= {100*GATE_SHARE:.0f}% ?)  "
              f"H-B={_pct(gt['local'])}  其余={_pct(gt['intra'])}  "
              f"排队帧={gt['frames']}  判定={gt['which']}  => {gt['verdict']}")
        # Q6：入场段亏空（批次 53）
        ge = gate_entry(ours, orig)
        print("=== Q6 入场段箱内对比（同一入场间隙下两侧谁更慢）===")
        print(f"{'间隙箱':>10s} {'n(我们)':>8s} {'n(原版)':>8s} {'v_entry(我们)':>13s}"
              f" {'v_entry(原版)':>13s} {'Δ':>7s}  {'可比':>4s}")
        for x in ge["rows"]:
            mark = "✓" if x["comparable"] else "·"
            print(f"{x['key']:>10s} {x['n_ours']:8d} {x['n_orig']:8d}"
                  f" {_fmt(x['v_ours']):>13s} {_fmt(x['v_orig']):>13s}"
                  f" {_fmt(x['delta']):>7s}  {mark:>4s}")
        print(f"[gate0-entry] 可比箱={ge['n_comparable']}  其中我们低 ≥{BEHAV_DV:g} m/s 的={ge['n_big']}"
              f"  判定={ge['which']}  => {ge['verdict']}")
        # Q7：2-D 对照（间隙 × 前车速度）—— 批次 54 纠正 1-D 对照的变量缺失
        g2 = gate_entry2d(ours, orig)
        print("=== Q7 2-D 对照（间隙箱 × 前车速度箱；初速是二元函数，只控间隙等于没控）===")
        print(f"{'格（间隙|前车速度）':>26s} {'n我们':>6s} {'n原版':>6s} {'v我们':>7s}"
              f" {'v原版':>7s} {'Δ':>7s}  可比")
        for x in g2["rows"]:
            if x["n_ours"] == 0 and x["n_orig"] == 0:
                continue
            print(f"{x['key']:>26s} {x['n_ours']:6d} {x['n_orig']:6d}"
                  f" {_fmt(x['v_ours']):>7s} {_fmt(x['v_orig']):>7s}"
                  f" {_fmt(x['delta']):>7s}  {'✓' if x['comparable'] else '·'}")
        print(f"[gate1-2d] 可比格={g2['n_comparable']}  我们低 ≥{BEHAV_DV:g} 的={g2['n_big']}"
              f"  在阈值内={g2['n_within']}  判定={g2['which']}  => {g2['verdict']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
