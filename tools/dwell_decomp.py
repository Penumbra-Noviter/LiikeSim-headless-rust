#!/usr/bin/env python
"""停留时间四段分解探针（只读，三列对照；ADR-6 第一段 / T-58A）。

问题：ADR-6 的定量支点是「平均停留时间 W = L/λ」——原版 67.0 s、本实现默认 76.4 s、
`LS_MIN_GAP_EXTRA=0` 115.2 s。本探针把每辆车的**在网停留时间**拆到四个空间段，
用同一份轨迹 CSV 做三列对照，回答「多出来的停留时间花在哪一段」。

四段定义（**互斥且穷尽**，故四段之和 = 该车在网总时长；见下方「闭合校验」）
--------------------------------------------------------------------------
按每帧的 (edge, pos) 分桶，一帧只进一个桶：

| 段 | 判据（本实现 / 原版同一空间口径） | 语义 |
|---|---|---|
| `entry` | 在 `edge 1`（主线）或 `edge 5`（匝道）上 | 入口路段占用（见 §口径边界） |
| `travel` | 其余路段行驶：`edge 2`、`edge 3` 非合流带、`edge 4` | 路段行驶 |
| `merge` | `edge 3` 且 `pos >= L3 - merge_zone`（默认 30 m） | 合流带（本实现 `ZIP_APPROACH_ZONE` 的作用区） |
| `connector` | 连接器上 | 连接器占用 |

连接器判据两侧相反（`CODE_WIKI.md` §8.3，**必须按列各自判**）：
- 本实现：`pos < 0`（`pos ∈ (-conn_len, 0)`，`edge` 记**下游**）；
- 原版：`is_transfer == 1`（`position` 是**连接器进度**，`edge` 记**上游**）。
四段的 `edge` 归属因此在两侧不同，但**分桶在两侧指同一块地面**：连接器永远进 `connector`，
不会被算进 `entry`/`travel`。

口径边界（写清楚，避免把不在这份 CSV 里的东西算进来）
----------------------------------------------------
1. **「入口等待」只含入库后的入口路段占用**。原版/本实现都在入口车道有车时把需求
   **顺延到下一秒**（`CODE_WIKI.md` §3.8），那段等待发生在车**还没进路网**时，
   CSV 里没有它、`W = L/λ` 里也没有它（L 只数在网车）。实测三列在 `entry` 段的
   停驶比例都是 **0.00%** ⇒ 入口段的额外时间全是「慢速滚动」，不是停车等待。
   若将来要把入库前的顺延算进来，那是另一个口径（需求侧队列），不属本探针。
2. **`merge` 带取 30 m 进口区间（标定项 `ZIP_APPROACH_ZONE`），不是源码字面**：
   源码 `zipperMergeVehicles` 的收录式是 `(L3 - pos) + conn_len < 30`，本路网
   `conn_len(3→4) = 30.29 > 30` ⇒ 源码字面上 `edge 3` 上**没有**车进合流队列，
   只有已在连接器上的车参与。本实现默认另加最后 30 m 进口带（标定项），
   故 `merge` 段是「本实现实际受合流约束的地面」。原版在同一空间带内不受
   zipper 约束，它的合流排队发生在 **连接器**（`connector` 段的停车比例 2.57%
   vs 我们 0.00%）——判读时两侧 `merge` 段不能当作「同一机制」直接对比。
3. **路段长度用几何折线长**（`CODE_WIKI.md` §8.5，TD-38 后的单一口径），
   不是 XML `length` 属性：`L1 209.232535 / L2 112.540022 / L3 112.340003 /
   L4 300.0 / L5 150.003569`（由 `<route geom>` 端点距离得出）。
   `--merge-zone` 只改 `merge`/`travel` 的分界，不改 `entry`/`connector`。
   `--merge-downstream M`（默认 0）是**敏感性**开关：本实现的合流队列按标定口径
   还含「已过合流点、在 `edge 4` 前 M 米内」的车（`src/sim.rs::zipper_constraints`
   收录点②）；主口径不含它们（过合流点即算路段行驶），敏感性值单独报告。

闭合校验（**两份，缺一不可**；>5% 一律 exit 2，不带病出结论）
------------------------------------------------------------
- **A. 四段可加**：`Σ(段车秒)/车数` 应等于「每车在网时长均值」（`last_seen - first_seen`）。
  逐车采样连续时两者差恰为 `dt`（首帧计入占用、不计入 `last-first`），故
  `(Σ段均值 - dt)` 与 `trip_mean` 必须逐位相等；`closure_err` 打印这一比值。
  非连续采样（数据断点）会让 A 失败 ⇒ 该测量作废。
- **B. 与 ADR-6 的 W 口径对齐**：`W_i = 段车秒 × T_window / (span × N1)`，
  `ΣW_i` 必须等于 `W = L/λ`（`L = 车秒/span`、`λ = N1/T_window`）。这是**代数恒等**，
  闭合误差恒 0，作用是证明「分解没漏车秒」。⚠ 它**不是**平均停留时间：
  λ 只数 `edge 1` 到达数，而 L 含匝道车（本路网匝道约占 25%），且 L 的窗口是整跑
  `span`、λ 的窗口是 300–3600 s ⇒ `W` 约为 `trip_mean × 1.27–1.33`，
  随匝道占比与窗口端点漂移。故**判读用每车停留时间（A 口径）**，
  `W` 列只用于与 ADR-6/票面数字逐字对齐。

判据（预注册，**照抄 ADR-6 / TD-136，不放宽**）
--------------------------------------------
对 `extra=0` 与原版的**总差** Δ 逐段求占比：
`>= 60%` ⇒ 该段为「停留时间主因」，第二段只针对该段；
`< 40%` ⇒ 四段分散，ADR-6 判「无法支撑」、退回方案 A 结账。
⚠ **40%–60% 是预注册规则的未覆盖区间**：本探针如实打印该区间标签（`GAP`），
**不**替调用方裁决（ADR-6 的启动条件是「给出单一主因段」，故未达 60% 即不启动第二段；
但这句裁量留给文档与用户，不由脚本偷偷补一条阈值）。

用法
----
    python tools/dwell_decomp.py runs/orig_sock_highM/traj.csv:ORIG \\
        runs/b37_stopped_hold.csv:DEFAULT .scratch/batch57-chain/ge0.csv:EXTRA0 \\
        --baseline ORIG

`path:label` 可重复传；不给 label 时用文件基名。`--baseline` 指定对照列（默认第一列）。
敏感性：`--merge-zone 15|60`（合流带长度）与 `--merge-downstream 30`（下游合流队列）。
退出码：`0` 全部跑通且闭合 / `1` 输入不可用（文件、表头、空轨迹）/
`2` 闭合校验失败（>5%，口径不成立）。所有列名均按表头自适应（`pos`/`position`、
`is_transfer`）。
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

__all__ = ["analyse", "report", "main"]

ZONES = ("entry", "travel", "merge", "connector")

# 几何折线长（CODE_WIKI.md §8.5；由 <route geom> 端点距离得出，非 XML length 属性）
ROAD_LEN = {
    1: 209.232535,
    2: 112.540022,
    3: 112.340003,
    4: 300.0,
    5: 150.003569,
}

# 连接器长度（CODE_WIKI.md §8.6 三分支口径的实测量；仅用于「时间占比 vs 里程占比」诊断）
CONN_LEN = {
    (1, 2): 20.32,
    (5, 2): 40.27,
    (2, 3): 14.00,
    (3, 4): 30.29,
}

INJECT_EDGE = 1  # r5_accept.py 的 inject_edge1 口径
INJECT_T0 = 300.0
INJECT_T1 = 3600.0
HALT_SPEED = 0.1  # m/s，与 r5_accept / stop_dwell 的 halting 口径一致
DEFAULT_MERGE_ZONE = 30.0  # m，ZIP_APPROACH_ZONE（标定项）
SPEED_BIN = 0.1  # m/s，速度直方图分辨率（用于 p10/p50/p90）
MAX_SPEED_BIN = 3400  # 340 m/s 上盖，防御脏数据
CLOSURE_TOL = 0.05  # 闭合误差上限（5%）
CONN_DEST = {1: 2, 5: 2, 2: 3, 3: 4}  # 原版连接器 edge=上游 → 下游；本实现 edge 已是下游


def _open_rows(path: Path) -> tuple[list[str], object]:
    """打开 CSV 并返回 (表头, 行迭代器)；文件不可读直接抛 OSError。"""
    fh = open(path, "r", encoding="utf-8-sig", errors="replace", newline="")
    rd = csv.DictReader(fh)
    return list(rd.fieldnames or []), rd


def _pct(hist: list[int], q: float) -> float:
    """从 0.1 m/s 直方图取分位数（返回桶中值）。"""
    total = sum(hist)
    if total == 0:
        return 0.0
    want = total * q
    acc = 0
    for i, n in enumerate(hist):
        acc += n
        if acc >= want:
            return (i + 0.5) * SPEED_BIN
    return (len(hist) - 1) * SPEED_BIN


def _hist_add(hist: list[int], speed: float) -> None:
    """把一个速度样本计入直方图（越界样本夹到端点桶）。"""
    i = int(speed / SPEED_BIN)
    i = 0 if i < 0 else (MAX_SPEED_BIN - 1 if i >= MAX_SPEED_BIN else i)
    hist[i] += 1


def analyse(
    path: Path,
    merge_zone: float = DEFAULT_MERGE_ZONE,
    merge_downstream: float = 0.0,
) -> dict:
    """把一份轨迹 CSV 聚合成四段停留时间与闭合校验所需的全部量。

    `merge_downstream > 0` 时把 `edge 4` 前 `merge_downstream` 米也算进 `merge`
    （**只用于敏感性**：本实现的合流队列按标定口径确实含「已过合流点的下游车」，
    见 `src/sim.rs::zipper_constraints` 收录点②；主口径默认 0 = 不含）。

    返回字段（都是**原始计数**，报表层再做除法）：
    `dt`、`dt_share`、`span`、`rows`、`skipped`、`n_veh`、`frames`（段→帧数）、
    `halt`（段→停驶帧数）、`speed_hist`（段→直方图）、`edge_frames`、`edge_hist`、
    `cohort_frames`（(cohort, 段)→帧数）、`cohort_n`、`trips`（逐车 last-first 列表）、
    `occ`（逐车帧数）、`n1`、`conn_dest`、`bad_cohort`。
    """
    frames: Counter = Counter()
    halt: Counter = Counter()
    speed_hist: dict[str, list[int]] = {z: [0] * MAX_SPEED_BIN for z in ZONES}
    edge_frames: Counter = Counter()
    edge_hist: dict[int, list[int]] = defaultdict(lambda: [0] * MAX_SPEED_BIN)
    cohort_frames: Counter = Counter()
    cohort_n: Counter = Counter()
    conn_dest: Counter = Counter()

    dt_hist: Counter = Counter()
    last_t: dict[str, float] = {}
    n_frames: Counter = Counter()
    first: dict[str, float] = {}
    last: dict[str, float] = {}
    first_edge: dict[str, int] = {}
    first_on_inject: dict[str, float] = {}

    rows = skipped = bad_cohort = 0
    fieldnames, rd = _open_rows(path)
    need = ("sim_time", "vehicle_id", "edge", "speed")
    missing = [c for c in need if c not in fieldnames]
    if missing:
        raise ValueError(f"缺少必需列 {missing}；表头 = {fieldnames}")
    has_pos = "pos" in fieldnames
    has_transfer = "is_transfer" in fieldnames
    if not has_pos and "position" not in fieldnames:
        raise ValueError("既无 `pos` 也无 `position` 列 ⇒ 无法定位合流带/连接器")
    if not has_pos and not has_transfer:
        raise ValueError("用 `position` 但缺 `is_transfer` 列 ⇒ 无法区分连接器相位")

    for row in rd:
        rows += 1
        try:
            t = float(row["sim_time"])
            vid = row["vehicle_id"]
            speed = float(row["speed"])
            edge = int(row["edge"])
            if has_pos:
                pos = float(row["pos"])
                on_conn = pos < 0
            else:
                pos = float(row["position"])
                on_conn = has_transfer and int(float(row.get("is_transfer") or 0)) == 1
        except (KeyError, TypeError, ValueError):
            skipped += 1
            continue

        # --- 帧级状态（顺序重要：connector 先判，避免本实现 edge=下游 把连接器算进路段）
        if on_conn:
            zone = "connector"
            dest = edge if has_pos else CONN_DEST.get(edge, edge)
            conn_dest[dest] += 1
        elif edge == 1 or edge == 5:
            zone = "entry"
        elif edge == 3 and pos is not None and pos >= ROAD_LEN[3] - merge_zone:
            zone = "merge"
        elif merge_downstream > 0 and edge == 4 and pos is not None and pos <= merge_downstream:
            zone = "merge"
        else:
            zone = "travel"

        # --- 逐车状态
        if vid not in first:
            first[vid] = t
            first_edge[vid] = edge
            if edge in (1, 5):
                cohort_n["main" if edge == 1 else "ramp"] += 1
            else:
                cohort_n["other"] += 1
                bad_cohort += 1
        prev = last_t.get(vid)
        if prev is not None:
            dt_hist[round(t - prev, 3)] += 1
        last_t[vid] = t
        last[vid] = t
        n_frames[vid] += 1
        if edge == INJECT_EDGE and vid not in first_on_inject:
            first_on_inject[vid] = t

        cohort = "main" if first_edge[vid] == 1 else ("ramp" if first_edge[vid] == 5 else "other")
        frames[zone] += 1
        cohort_frames[(cohort, zone)] += 1
        edge_frames[edge] += 1
        _hist_add(speed_hist[zone], speed)
        _hist_add(edge_hist[edge], speed)
        if speed < HALT_SPEED:
            halt[zone] += 1

    if not first:
        raise ValueError("轨迹为空（没有任何可解析的行）")
    if not dt_hist:
        raise ValueError("每辆车只有 1 帧 ⇒ 无法确定 dt、也无法做闭合校验")
    dt_mode, dt_n = dt_hist.most_common(1)[0]
    if dt_mode <= 0:
        raise ValueError(f"非法帧间隔 dt = {dt_mode}")
    span = max(last.values()) - min(first.values())
    n1 = sum(1 for vid, t0 in first_on_inject.items() if INJECT_T0 <= t0 <= INJECT_T1)
    trips = [last[v] - first[v] for v in first]
    occ = [n_frames[v] for v in first]
    return dict(
        path=str(path), dt=dt_mode, dt_share=dt_n / max(sum(dt_hist.values()), 1),
        span=span, rows=rows, skipped=skipped, n_veh=len(first),
        frames=frames, halt=halt, speed_hist=speed_hist,
        edge_frames=edge_frames, edge_hist=dict(edge_hist),
        cohort_frames=cohort_frames, cohort_n=cohort_n,
        trips=trips, occ=occ, n1=n1, conn_dest=conn_dest, bad_cohort=bad_cohort,
        merge_zone=merge_zone, merge_downstream=merge_downstream,
    )


def _summary(st: dict) -> dict:
    """由原始计数派生报表量（每车秒、份额、闭合误差、W 口径）。"""
    dt, n = st["dt"], st["n_veh"]
    total_frames = sum(st["frames"][z] for z in ZONES)
    occ_mean = total_frames * dt / n
    trip_mean = sum(st["trips"]) / n
    t_win = INJECT_T1 - INJECT_T0
    lam = st["n1"] / t_win
    level = sum(st["occ"]) * dt / st["span"]
    w_adr = level / lam if lam > 0 else 0.0
    zone_sec = {z: st["frames"][z] * dt / n for z in ZONES}
    # W 口径的段贡献：Σ 必须 == w_adr（algebraic identity）；n1 == 0 时无定义，置 0
    zone_w = (
        {z: st["frames"][z] * dt * t_win / (st["span"] * st["n1"]) for z in ZONES}
        if st["n1"] else {z: 0.0 for z in ZONES}
    )
    # 段长度（cohort 加权；用于「时间占比 vs 里程占比」诊断）
    share_main = st["cohort_n"]["main"] / n
    share_ramp = st["cohort_n"]["ramp"] / n
    zone_len = {
        "entry": share_main * ROAD_LEN[1] + share_ramp * ROAD_LEN[5],
        "travel": ROAD_LEN[2] + (ROAD_LEN[3] - st["merge_zone"]) + ROAD_LEN[4]
        - st["merge_downstream"],
        "merge": st["merge_zone"] + st["merge_downstream"],
        "connector": share_main * (CONN_LEN[(1, 2)] + CONN_LEN[(2, 3)] + CONN_LEN[(3, 4)])
        + share_ramp * (CONN_LEN[(5, 2)] + CONN_LEN[(2, 3)] + CONN_LEN[(3, 4)]),
    }
    route_len = sum(zone_len.values())
    strict_gap = (occ_mean - dt) - trip_mean
    closure_err = strict_gap / trip_mean * 100 if trip_mean else float("inf")
    return dict(
        dt=dt, n=st["n_veh"], span=st["span"], rows=st["rows"], skipped=st["skipped"],
        total_frames=total_frames, occ_mean=occ_mean, trip_mean=trip_mean,
        trip_p50=_quantile(st["trips"], 0.5), trip_p90=_quantile(st["trips"], 0.9),
        level=level, lam=lam, n1=st["n1"], w_adr=w_adr,
        zone_sec=zone_sec, zone_w=zone_w, zone_len=zone_len, route_len=route_len,
        closure_err=closure_err, strict_gap=strict_gap,
        bad_cohort=st["bad_cohort"], conn_dest=st["conn_dest"],
    )


def _quantile(values: list[float], q: float) -> float:
    """简单分位数（最近秩），用于 trip 时长。"""
    if not values:
        return 0.0
    s = sorted(values)
    i = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
    return s[i]


def _fmt_pct(x: float) -> str:
    return f"{x * 100:5.2f}%"


def report(items: list[tuple[str, dict]], baseline: str | None, out_json: str = "") -> int:
    """打印每列明细 + 跨列 Δ 表；返回退出码（0 / 2）。"""
    anchors = []
    for label, st in items:
        s = _summary(st)
        anchors.append((label, s))
        print("=" * 96)
        print(f"[{label}] {st['path']}")
        print(f"  车数={s['n']}  行={s['rows']}  跳过={s['skipped']}  dt={s['dt']:g}s"
              f"（占比 {st['dt_share']*100:.2f}%）  时长={s['span']:.0f}s")
        print(f"  在网车秒={s['total_frames']*s['dt']:.0f}  L={s['level']:.3f}  "
              f"N1={s['n1']}  λ={s['lam']:.4f}  W=L/λ={s['w_adr']:.1f}s")
        print(f"  每车停留：mean={s['trip_mean']:.2f}s  p50={s['trip_p50']:.2f}s  "
              f"p90={s['trip_p90']:.2f}s  |  四段均值之和={s['occ_mean']:.2f}s  "
              f"闭合误差(strict)={s['closure_err']:+.3f}%  (严格差={s['strict_gap']:+.4f}s)")
        if st["bad_cohort"]:
            print(f"  ⚠ first_edge 不在 (1,5) 的车 {st['bad_cohort']} 辆（cohort=other）")
        print(f"  连接器帧按下游 edge 分：{dict(sorted(s['conn_dest'].items()))}")
        print(f"  {'段':10s} {'秒/车':>8s} {'时间占比':>8s} {'停驶%(帧)':>10s} {'p10/p50/p90 m/s':>20s} "
              f"{'主线段':>8s} {'匝道段':>8s} {'长度m':>7s} {'时间/里程':>8s}")
        for z in ZONES:
            hist = st["speed_hist"][z]
            f = st["frames"][z]
            halt_pct = st["halt"][z] / f * 100 if f else 0.0
            tshare = s["zone_sec"][z] / s["occ_mean"] if s["occ_mean"] else 0.0
            lshare = s["zone_len"][z] / s["route_len"] if s["route_len"] else 0.0
            ratio = tshare / lshare if lshare else 0.0
            sp = f"{_pct(hist, 0.1):5.1f}/{_pct(hist, 0.5):5.1f}/{_pct(hist, 0.9):5.1f}"
            print(f"  {z:10s} {s['zone_sec'][z]:8.2f} {_fmt_pct(tshare):>8s} "
                  f"{halt_pct:6.2f}%({st['halt'][z]:<4d}) "
                  f"{sp:>20s} {st['cohort_frames'][('main', z)]*s['dt']/max(st['cohort_n']['main'],1):8.2f} "
                  f"{st['cohort_frames'][('ramp', z)]*s['dt']/max(st['cohort_n']['ramp'],1):8.2f} "
                  f"{s['zone_len'][z]:7.1f} {ratio:8.2f}")
        print(f"  {'合计':10s} {s['occ_mean']:8.2f} {_fmt_pct(1.0):>8s}")
        print(f"  逐 edge 帧数：{dict(sorted(st['edge_frames'].items()))}")
        w_sum = sum(s["zone_w"].values())
        print(f"  W 口径段和 ΣW_i={w_sum:.2f}s  vs  W=L/λ={s['w_adr']:.2f}s  "
              f"差={w_sum - s['w_adr']:+.4f}s（恒等式）")
        if abs(s["closure_err"]) > CLOSURE_TOL * 100:
            print(f"  ✗ 闭合校验 A 失败：|{s['closure_err']:+.2f}%| > {CLOSURE_TOL*100:.0f}%"
                  f" ⇒ 本列测量作废（先修口径）")

    # ---------- 跨列对照 ----------
    labels = [lab for lab, _ in anchors]
    diffs: dict[str, float] = {}
    d_total = 0.0
    if len(anchors) >= 2:
        base = baseline if baseline in labels else labels[0]
        bs = dict(anchors)[base]
        print("=" * 96)
        print(f"跨列对照（基线 = {base}）")
        print(f"  {'段':10s} " + " ".join(f"{lab:>10s}" for lab in labels) +
              f" {'Δ末-基线':>10s} {'占Δ%':>7s}")
        last = anchors[-1][1]
        for z in ZONES:
            vals = [s["zone_sec"][z] for _lab, s in anchors]
            d = last["zone_sec"][z] - bs["zone_sec"][z]
            diffs[z] = d
            print(f"  {z:10s} " + " ".join(f"{v:10.2f}" for v in vals) + f" {d:10.2f}")
        d_total = last["occ_mean"] - bs["occ_mean"]
        print(f"  {'合计':10s} " + " ".join(f"{s['occ_mean']:10.2f}" for _lab, s in anchors) +
              f" {d_total:10.2f}")
        print(f"  {'Δ占比':10s} " + " ".join(f"{'':>10s}" for _ in labels) + " " +
              " ".join(f"{(diffs[z]/d_total*100 if d_total else 0):6.2f}%" for z in ZONES))

        print(f"  {'W_i':10s} " + " ".join(f"{s['zone_w'][z]:10.2f}" for _lab, s in anchors))
        w_diff = {z: last["zone_w"][z] - bs["zone_w"][z] for z in ZONES}
        w_total = sum(w_diff.values())
        print(f"  {'ΔW_i占比':10s} " + " ".join(f"{'':>10s}" for _ in labels) + " " +
              " ".join(f"{(w_diff[z]/w_total*100 if w_total else 0):6.2f}%" for z in ZONES))

    # ---------- 预注册判据（机械标签，不裁决） ----------
    if len(anchors) < 2 or d_total == 0:
        print("  ⓘ 单列或零差 ⇒ 预注册判据不适用（需至少两列且总差 ≠ 0）")
    else:
        worst = max(diffs, key=lambda z: abs(diffs[z]))
        share = diffs[worst] / d_total
        if share >= 0.60:
            band = ">=60% ⇒ 单一主因段（第二段只针对该段）"
        elif share < 0.40:
            band = "<40% ⇒ 四段分散（ADR-6 判「无法支撑」）"
        else:
            band = "40%-60% ⇒ GAP（预注册规则未覆盖；不自动启动第二段）"
        print(f"  预注册判据：最大段 = {worst}  Δ={diffs[worst]:+.2f}s  "
              f"占总差 {d_total:+.2f}s 的 {share*100:.2f}%")
        print(f"  机械标签：{band}")
        print("  （脚本不裁决；ADR-6 的启动条件是「给出单一主因段」，未达 60% 即无单一主因段）")

    if out_json:
        with open(out_json, "w", encoding="utf-8") as fh:
            json.dump({lab: {k: v for k, v in s.items() if k != "speed_hist"} for lab, s in anchors},
                      fh, ensure_ascii=False, indent=2, default=str)
        print(f"  JSON 已写：{out_json}")

    bad = [lab for lab, s in anchors if abs(s["closure_err"]) > CLOSURE_TOL * 100]
    if bad:
        print(f"✗ 闭合失败列：{bad}")
        return 2
    return 0


def _split_item(item: str) -> tuple[str, str]:
    """解析 `path[:label]`；仅当 `:` 前的部分确实是存在的文件时才当分隔符。

    必须这样判：Windows 绝对路径自带盘符冒号（`D:\\...`），无条件 `rpartition(":")`
    会把盘符当分隔符、把错误信息里的路径截成 `D`。
    """
    p = Path(item)
    if p.exists():
        return item, p.stem
    head, sep, lab = item.rpartition(":")
    if sep and Path(head).is_file():
        return head, (lab or Path(head).stem)
    return item, p.stem


def main(argv: list[str] | None = None) -> int:
    """命令行入口：逐列分析 → 报表 → 退出码。"""
    ap = argparse.ArgumentParser(description="停留时间四段分解探针（只读）")
    ap.add_argument("csvs", nargs="+", help="path 或 path:label")
    ap.add_argument("--baseline", default=None, help="跨列对照的基线 label（默认第一列）")
    ap.add_argument("--merge-zone", type=float, default=DEFAULT_MERGE_ZONE,
                    help=f"合流带长度（m，默认 {DEFAULT_MERGE_ZONE:g}）")
    ap.add_argument("--merge-downstream", type=float, default=0.0,
                    help="敏感性：把 edge4 前 M 米也算进 merge（默认 0 = 不含）")
    ap.add_argument("--json", default="", help="把派生统计写成 JSON")
    args = ap.parse_args(argv)

    if args.merge_zone <= 0 or args.merge_zone >= ROAD_LEN[3]:
        print(f"✗ --merge-zone 必须在 (0, {ROAD_LEN[3]:g}) 内，收到 {args.merge_zone}", file=sys.stderr)
        return 1
    if not 0 <= args.merge_downstream < ROAD_LEN[4]:
        print(f"✗ --merge-downstream 必须在 [0, {ROAD_LEN[4]:g}) 内，收到 {args.merge_downstream}",
              file=sys.stderr)
        return 1
    if args.merge_downstream > 0 and args.merge_zone + args.merge_downstream >= ROAD_LEN[3] + ROAD_LEN[4]:
        print("✗ --merge-zone + --merge-downstream 过大", file=sys.stderr)
        return 1

    items = []
    for item in args.csvs:
        path, label = _split_item(item)
        p = Path(path)
        if not p.is_file():
            print(f"✗ 文件不存在：{path}", file=sys.stderr)
            return 1
        try:
            items.append((label, analyse(p, args.merge_zone, args.merge_downstream)))
        except (ValueError, OSError) as exc:
            print(f"✗ {path}: {exc}", file=sys.stderr)
            return 1
    return report(items, args.baseline, args.json)


if __name__ == "__main__":
    sys.exit(main())
