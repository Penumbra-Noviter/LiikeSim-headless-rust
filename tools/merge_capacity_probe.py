#!/usr/bin/env python
"""合流区通行能力会计探针（只读；回答批次 51 spec §4 的四问，两侧同口径并排）。

问题：出口流量 `(3,4)` 本实现 **2957** vs 原版 **3505** veh/h（−16%），是唯一能同时解释
merge/ramp 速度、`inject_edge1` 回压与拥堵惩罚四项出带的量（批次 50 收口结论）。本探针把
「548 veh/h 的缺口」拆成四笔账，并为 Gate 0 提供判据。**纯只读**：不改 `src/**`。

口径（**先落盘再测量**，与既有工具一致，否则数字不可比）
-------------------------------------------------------------------------
- **加载**：唯一入口 `flow_compare.load(path, extra_cols=EXTRA_COLS)` —— 不重推第三份 CSV
  解析器。列名两侧自适应（本实现 `pos`，原版 `position` / `is_transfer`）。
- **窗口 `[600, 3600] s`（3000 s）= Q1 流量口径**。该窗口**逐位复现** spec §3 的 `(3,4)
  2957/3505`、`(5,2) 782/827`，`(1,2)` 差 0.5%；换 `[300,3600]` 会系统性低 2–4%（旧口径）。
- **流量 = 该 edge 上「首次出现」落在窗口内的车辆数 / 窗口长**（`inject_rate.py` 同口径），
  `edge` 用 **CSV 列**不用几何分类：`flow_compare.classify` 的 edge1 x 带与匝道下坡段重叠，
  会把匝道车误记为 edge1（实测几何口径 `(1,2)` 虚高 37%）。
- **连接器样本两侧同口径**（`CODE_WIKI.md` §8.3）：原版 `is_transfer=1` 时 `edge` 记**上游**、
  `position` 是**连接器进度（正）**；本实现 `pos < 0`、`edge` 是**下游**。统一成
  `pos_eff`（到下游路段起点的负里程）：本实现 = `pos`；原版 transfer 行 = `position - conn_len`。
  `conn_len` / `road_len` **从数据反推**（每个生产者、每条 `(from_edge, from_lane)` 的进度上界 /
  每条 edge 的 `pos` 上界）并打印供自校验，不写死进判据。
  ⚠ **输入必须是完整轨迹**（从 t≈0 跑到结束的全量 dump）。反推依赖「每条连接器上都真的跑过车」：
  截断/切片/合成 dump 会让某条连接器的进度上界停在 0 或停在半路 ⇒ `conn_len` 偏小 ⇒ 原版
  `pos_eff = position - conn_len` 被系统性抬高，Q2/Q4 的分母与分布两侧不再可比（最小反例：
  只含 `position=0` 的 transfer 行 ⇒ `conn_len` 推成 0.0 而真值 30.0）。本工具对此打 `⚠` 警告
  （`[warn]` 前缀，逐条说明哪条 `(from_edge, from_lane)` 可疑），但**不改变退出码**——
  完整轨迹不会触发，切片输入的数字请勿与全量数字并排比较。
- **`s` = 到合流点的剩余距离**（`zipper_constraints` 的定义）：路段车 = `(road_len - pos) +
  conn_len(from_lane)`；连接器/下游车 = `-pos_eff`。
- **本路网唯一合流点 = `to=(4,2)`，进口 = edge3 的 lane2 / lane3**（`build_merge_points` 按
  「同一 `(node, to_edge, to_lane)` 由 ≥2 条不同 `from_lane` 汇入」推导）。**3-1 不参与合流**。
- 停驶/慢车阈值 `speed < 0.5 m/s`（spec §4 原文）；Q2 的「已进合流区」= `pos_eff >= 82 m`
  （= `road_len(3) 112.34 - ZIP_APPROACH_ZONE 30`，spec 原文取整）。

四问与判据（预注册，见 spec §4）
-------------------------------------------------------------------------
- **Q1 合流点通关**：`(3,4)` 出口流量 veh/h（另给 `(1,2)`/`(5,2)` 供 spec §3 对表）；连接器
  `3→4` 的**占用时长** = 「首次进入该连接器 → 首次落到 edge4 路段上」的时长（p50/p95/max）。
- **Q2 并道等待**：edge3 三车道（3-1/3-2/3-3）上 `pos_eff >= 82` 且 `speed < 0.5` 的样本数/占比，
  以及**连续停驶段**时长分位（段 = 同车连续帧满足该判据，`dt = 0.1 s`，段内换车道不切）。
- **Q3 下游回压**：edge4 每帧车辆数（密度 p95）与慢车数（= 排队长度）分位、速度分位；
  **回压是否传到 edge3 末端** = 「edge4 慢车数 `>= 2` 的帧」与「其余帧」上 edge3 末端
  （`pos_eff >= 82`）均速之差 `Δv_end`（负值 = 有回压耦合）。
- **Q5 逐边密度-速度**：窗口内按 CSV `edge` 列（**连接器样本剔除**）统计每条边的
  **帧均车数**（= 样本数 / 窗口帧数）、**均速**、**停驶占比**（`speed < 0.5`）。这是
  `DEV_LOG.md`〈批次 51A〉「同密度下各边慢 1.1–2.0 m/s、匝道车数 1.73× 速度 0.55×」那张表的
  生产者（评审 P1：该表原先无入库脚本可复现）。
- **Q4 5 m 双计在运行时的生效面**：离线重建合流队列（按 `s` 升序取**相邻对**，源码
  `entries.windows(2)` 只约束相邻成员）⇒ 每个候选样本上**实际使用的 `gap_extra`**：
  ego 的 `pos_eff < entry_zone(15 m)` 取 `entry_gap_extra = 2.0`，否则 `min_gap_extra = 5.0`
  （`cap_zip` → `follow_speed_for` 的分支）。净要求间距 = `zip_extra_gap(5) + min_gap(2.5) +
  gap_extra` ⇒ **12.5 m / 9.5 m**；源码口径 = `zip_extra_gap(5) + min_gap(2.5)` = **7.5 m**。
  **生效面** = 用 `_follow` 把 `follow_speed_with_extra` **逐字复刻**、对同一 `(ego 速度,
  pred 速度, gap)` 分别按「本实现 extra」与「源码 extra=0」算目标速度，两者相差 `> 0.05 m/s`
  的样本占比。**不用「观测间距落在 [7.5, required) 带内」的近似**：`maximum_safe_stop_speed`
  对负 gap 一律返回 0 并被 `emergency_decel` 分支接管，那个分支两侧输入相同 ⇒ 按间距分带会把
  「两侧结果完全一样」的样本算成生效，虚高数倍。
- **Gate 0**（spec §4 硬前门，判据写死、不许中途放宽）：`q4_eff >= 10%` **且** 主缺口 ∈
  {并道等待, 合流点通关} ⇒ `T-51B 开工`；主缺口 = 下游回压 ⇒ `收口`。三个缺口指数都是
  「缺口占总量的比例」（同量级可直接比大小）：`G_wait = halt_share(ours) - halt_share(orig)`、
  `G_pass = 1 - flow34(ours)/flow34(orig)`、`G_back = max(0, 1 - v50_e4(ours)/v50_e4(orig))`；
  主缺口 = `argmax`。**并列条款（预注册）**：最大值与次大值相差 `< 0.05` ⇒ 判「分散」并按保守侧
  处置（= 收口，因为「开工」要求缺口**集中**在等待/通关），偏差记进 `DEV_LOG.md`。
  ⚠ `G_pass` 是「`(3,4)` 出口流量缺口」的代理，**不是**合流点自身的容量损失 —— 判读时必须
  同时看 `Q1 通关率 = flow(3,4)/flow(·,2)`：该值两侧都 ≈100% 时，缺口 100% 继承自上游供给。

用法
----
    python tools/merge_capacity_probe.py runs/b37_stopped_hold.csv:B37 runs/orig_sock_highM/traj.csv:ORIG

`path:label` 可重复传；**第 1 个生产者视为本实现、第 2 个视为原版**（`[gate0]` 只比较这两者，
多于两个时其余只出明细）。不给 label 时用文件基名。

退出码：`0` 跑通 / `1` 轨迹为空（无任何可解析行）/ `2` 文件读不到 /
`3` 表头缺必需列（`sim_time` / `vehicle_id` / `x` / `y` / `speed` —— 四问全部要速度，
缺 `speed` 时**报错而不是静默出 `n/a`**）。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from collections import defaultdict

from flow_compare import load

__all__ = ["analyse", "report", "gate0", "main"]

# ---- 口径常量（全部有出处；改一个就要在 DEV_LOG 记一次预测偏差） ----
EXTRA_COLS = ("pos", "position", "is_transfer")
# `edge`/`lane` 与位置列**必须在必需列里**：Q1–Q4 全部依赖它们，缺了会走到 `int(None)` 崩溃，
# 而崩溃的 exit 1 与「空轨迹」撞码（评审 S1/F2 的最小反例：只缺 `edge` ⇒ TypeError + exit 1）。
REQUIRED_COLS = ("sim_time", "vehicle_id", "x", "y", "speed", "lane", "edge")
POS_COLS = ("pos", "position")
T0, T1 = 600.0, 3600.0  # s，Q1 流量窗口（= 本探针口径；**与 r5_accept 的 300–3600 s 不同源**，见 docstring）
DT = 0.1  # s，采样间隔
MERGE_TO, MERGE_LANE = 4, 2  # 本路网唯一合流点 to=(4,2)
APPROACH_LANES = (2, 3)  # 该合流点的进口车道（edge3 的 lane2 / lane3）
APPROACH_POS_M = 82.0  # m，`pos_eff >= 此值` = 已进合流区（road_len(3) - 30）
ZIP_APPROACH_ZONE = 30.0  # m，`ZIP_APPROACH_ZONE`（src/sim.rs:127）兼 `ZIP_ZONE`（:115）
ZIP_EXTRA_GAP = 5.0  # m，`ZIP_EXTRA_GAP`（src/sim.rs:111，LS_ZIP_GAP）
MIN_GAP = 2.5  # m，XML `minGap`
MIN_GAP_EXTRA = 5.0  # m，`DEFAULT_MIN_GAP_EXTRA`（LS_MIN_GAP_EXTRA）
ENTRY_GAP_EXTRA = 2.0  # m，`DEFAULT_ENTRY_GAP_EXTRA`（LS_ENTRY_GAP）
ENTRY_ZONE = 15.0  # m，`DEFAULT_ENTRY_ZONE_M`（LS_ENTRY_ZONE）
SRC_NET_GAP = ZIP_EXTRA_GAP + MIN_GAP  # 7.5 m，源码口径（半车长之和之外）
CAR_LEN = 5.0  # m，本路网车型长度（半车长之和 = 2 × 2.5）
# 车型参数（`<vehicleProperty id=3 家用小轿车>`，本路网唯一车型；离线复刻跟驰公式用）
MAX_DECEL, EMERGENCY_DECEL, MAX_ACCEL, MAX_SPEED_CAP = 9.0, 8.0, 7.0, 33.33
TAU = 2.0
HALT_SPEED = 0.5  # m/s，spec §4 的「慢车/停驶」阈值
QUEUE_EDGE4_HALT = 2  # 辆，「edge4 有队列」的慢车数门槛（耦合条件的均值用）
EDGE4_LEN_M = 300.0  # m，密度换算（`road_len(4)` 实测 300.0）
GATE_EFF_MIN = 10.0  # %，Gate 0 的 Q4 生效面硬前门
GATE_TIE = 0.05  # 缺口指数并列阈值（预注册）
CONN_LEN_RATIO_TOL = 1.05  # 同一 from_edge 的兄弟连接器长度比容差（超出 ⇒ 输入疑似截断）
FLOW_EDGES = (1, 2, 4, 5)
SPEC_REF = {  # spec §3 的已知量级（本实现, 原版），仅作对表，不参与判据
    "flow34": (2957.0, 3505.0), "flow12": (2186.0, 2687.0), "flow52": (782.0, 827.0),
}


def _q(vals: list[float], q: float) -> float | None:
    """最近秩分位（`q ∈ [0,1]`）；空列表返回 `None`（不伪造 0）。"""
    if not vals:
        return None
    s = sorted(vals)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def _share(hit: int, total: int) -> float | None:
    """`hit/total`；分母为 0 时返回 `None`。"""
    return hit / total if total else None


def _fmt(v: float | None, digits: int = 2, unit: str = "") -> str:
    """数值格式化；`None` 打成 `n/a`。"""
    return "n/a" if v is None else f"{v:.{digits}f}{unit}"


def _pct(v: float | None, digits: int = 1) -> str:
    """比例格式化成百分比文本；`None` 打成 `n/a`。"""
    return "n/a" if v is None else f"{100.0 * v:.{digits}f}%"


def _vstop(gap: float, decel: float, headway: float, dt: float) -> float:
    """`maximum_safe_stop_speed` 的逐字复刻（SUMO Krauss，`src/sim.rs:3352`）。"""
    g = gap - 1e-9
    b = decel * dt
    if g < 0.0 or b <= 0.0:
        return 0.0
    t = max(headway, 0.0)
    s = dt
    n = math.floor(0.5 - (t - 0.5 * math.sqrt(s * s + 4.0 * (s * (2.0 * g / b - t) + t * t))) / s)
    r = (g - (0.5 * n * (n - 1.0) * b * s + n * b * t)) / (n * s + t)
    x = n * b + r
    return 0.0 if x < 0.1 else x


def _emergency_decel(gap: float, ego: float, pred: float, pred_decel: float) -> float:
    """`emergency_decel` 的逐字复刻（`src/sim.rs:3383`）；`gap` 是**未减 min_gap** 的原值。"""
    if gap <= 0.0:
        return EMERGENCY_DECEL
    d1 = 0.5 * ego * ego / (gap + 0.5 * pred * pred / max(pred_decel, 1e-9))
    return d1 if d1 <= pred_decel else 0.5 * (ego * ego - pred * pred) / gap


def _follow(ego: float, gap: float, pred: float, extra: float, dt: float) -> float:
    """`follow_speed_with_extra` 的逐字复刻（`src/sim.rs:3443` → `:3396`），用于算「5 m 双计」
    在两套口径下**实际算出的速度差** —— 比按间距分带判「生效面」更有据。"""
    gap_brake = gap + (0.0 if pred <= 0.0 else 0.5 * pred * pred / MAX_DECEL) - (MIN_GAP + extra)
    target = _vstop(gap_brake, MAX_DECEL, TAU, dt)
    orig = (ego - target) / dt
    if abs(MAX_DECEL - EMERGENCY_DECEL) > 1e-9 and orig > MAX_DECEL + 1e-9:
        sd = min(max(1.2 * _emergency_decel(gap, ego, pred, MAX_DECEL), MAX_DECEL), orig)
        target = ego - sd * dt
    vsafe = max(target, 0.0)
    return min(max(vsafe, max(ego - EMERGENCY_DECEL * dt, 0.0)),
               min(ego + MAX_ACCEL * dt, MAX_SPEED_CAP), MAX_SPEED_CAP)


def _split_row(r: tuple, orig_layout: bool) -> tuple:
    """把一行拆成 `(t, vid, speed, lane, edge, raw_pos, is_conn)`。

    `is_conn`：原版看 `is_transfer`，本实现看 `pos < 0`（`CODE_WIKI.md` §8.3）。
    `raw_pos` 在连接器行上语义两侧不同：原版是**进度**（需 `conn_len` 换算成负里程），
    本实现已经是负里程 —— 由调用方按 `orig_layout` 处理。
    """
    t, vid, _x, _y, sp, lane, edge, pos, position, tr = r
    is_conn = (tr == 1.0) if tr is not None else (pos is not None and pos < 0.0)
    if orig_layout:
        raw = position if position is not None else 0.0
    else:
        raw = pos if pos is not None else 0.0
    return t, vid, sp, int(lane), int(edge), raw, is_conn


def analyse(rows: list[tuple]) -> dict:
    """把一份轨迹 dump 拆成四问所需的统计（口径见模块 docstring）。"""
    if not rows:
        return {"error": "empty trajectory (no parsable rows)"}
    orig_layout = any(r[8] is not None for r in rows[:2000])
    # ---- 第一遍：反推 road_len / conn_len + 连接器 from_lane + 首现流量 ------
    road_len: dict[int, float] = {}
    conn_len: dict[tuple[int, int], float] = {}
    last_road: dict[str, tuple[int, int]] = {}
    first_seen: dict[int, dict[str, float]] = defaultdict(dict)
    conn_in: dict[str, float] = {}
    conn_out: dict[str, float] = {}
    conn_rows = 0
    for r in rows:
        t, vid, _sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
        if vid not in first_seen[edge]:
            first_seen[edge][vid] = t
        if is_conn:
            conn_rows += 1
            # 原版 `edge`/`lane` 记**上游**；本实现记**下游**，from_lane 由上一路段回推
            if orig_layout:
                fe, fl = edge, lane
            else:
                fe, fl = last_road.get(vid, (edge, lane))
            conn_len[(fe, fl)] = max(conn_len.get((fe, fl), 0.0), abs(raw))
            # 汇入 edge4 的**全部**连接器（3-1/3-2/3-3 三条）：原版记 `edge=3`，本实现记 `edge=4`
            if (orig_layout and fe == 3) or (not orig_layout and edge == MERGE_TO):
                conn_in.setdefault(vid, t)
        else:
            last_road[vid] = (edge, lane)
            if raw >= 0.0:
                road_len[edge] = max(road_len.get(edge, 0.0), raw)
            if edge == MERGE_TO and vid in conn_in:
                conn_out.setdefault(vid, t)

    flows = {e: {"n": sum(1 for t in d.values() if T0 <= t <= T1), "total": len(d)}
             for e, d in first_seen.items()}
    for e in FLOW_EDGES:
        f = flows.setdefault(e, {"n": 0, "total": 0})
        f["veh_h"] = f["n"] / (T1 - T0) * 3600.0
    conn_dwell = sorted(conn_out[v] - t0 for v, t0 in conn_in.items() if v in conn_out)
    rl3 = road_len.get(3, 0.0)
    cl34 = {fl: conn_len.get((3, fl), 0.0) for fl in APPROACH_LANES}

    # ---- conn_len 一致性守卫（评审 F1/S5）：反推长度只对「完整轨迹」成立 ----------
    # 同一 `from_edge` 的兄弟连接器物理等长（本路网实测差 ≤1%）⇒ 比值异常或长度为 0
    # 都意味着输入被截断/切片/合成，此时 `pos_eff` 换算会系统性偏移，Q2/Q4 两侧不可比。
    warn: list[str] = []
    by_from: dict[int, dict[int, float]] = defaultdict(dict)
    for (fe, fl), v in conn_len.items():
        by_from[fe][fl] = v
    for fe, lanes in sorted(by_from.items()):
        if fe == MERGE_TO:
            # 本实现布局下 `from_edge` 由「上一路段行」回推；若某车连接器入口帧的 `pos`
            # 恰好是 0.0（CSV 四舍五入会把 -7e-15 写成 `-0.0000` 并读回 -0.0，`-0.0 < 0`
            # 为 False ⇒ 被判成路段行），`last_road` 会被污染成合流目标边，
            # 该车后续连接器样本全部记到 `(MERGE_TO, ·)` 下。真实全量轨迹里 1,700,310 行中
            # 仅 1 行 `pos==0.0` 落在 edge4（实测），影响 1 辆车的样本、不影响 (3,·) 的最大值。
            warn.append(f"conn_len 出现 from_edge={MERGE_TO} 的键：某车连接器入口帧 pos 恰为 0.0 "
                        f"被判成路段行，from_lane 回推被污染（影响面 = 该车连接器样本）")
        for fl, v in sorted(lanes.items()):
            if v <= 0.0:
                warn.append(f"conn_len({fe}->{fl})=0.0：该连接器上没有带正进度的样本，"
                            f"位置列被当成 0（输入疑似截断/合成）")
        vals = [v for v in lanes.values() if v > 0.0]
        if len(vals) >= 2 and min(vals) > 0.0 and max(vals) / min(vals) > CONN_LEN_RATIO_TOL:
            warn.append(f"conn_len({fe}->*) 兄弟长度比 {max(vals) / min(vals):.3f} > "
                        f"{CONN_LEN_RATIO_TOL:g}（完整轨迹上应 ≈1.0）："
                        f"{ {fl: round(v, 3) for fl, v in sorted(lanes.items())} }")
    if rl3 <= 0.0:
        warn.append("road_len(3)=0.0：edge3 上没有带非负位置的样本（输入疑似截断/合成）")

    # ---- 第二遍：逐帧统计（窗口内） --------------------------------------
    by_t: dict[float, list[tuple]] = defaultdict(list)
    for r in rows:
        by_t[round(r[0], 1)].append(r)
    times = sorted(t for t in by_t if T0 <= t <= T1)

    ap_n = ap_halt = 0
    ap_lane: dict[int, list[int]] = defaultdict(lambda: [0, 0])
    ap_speed: list[float] = []
    e3end: list[float] = []
    e4_cnt: list[int] = []
    e4_halt: list[int] = []
    e4_v: list[float] = []
    couple: list[tuple[int, float]] = []
    open_run: dict[str, dict] = {}
    run_dur: list[float] = []
    run_lane: dict[int, int] = defaultdict(int)
    q4_n = 0
    q4_extra: dict[float, int] = defaultdict(int)
    q4_req: dict[float, int] = defaultdict(int)
    q4_obs: list[float] = []
    q4_dv: list[float] = []
    q4_lane: dict[int, int] = defaultdict(int)
    # 逐边密度-速度（Q5）：DEV_LOG〈批次 51A〉结论主证据的生产者（评审 P1：原先无入库脚本）
    edge_n: dict[int, int] = defaultdict(int)
    edge_v: dict[int, float] = defaultdict(float)
    edge_halt: dict[int, int] = defaultdict(int)

    for t in times:
        approach: list[tuple[str, int, float]] = []
        queue: list[tuple[float, str, int, float, float]] = []
        n4 = h4 = 0
        end_v: list[float] = []
        for r in by_t[t]:
            _t, vid, sp, lane, edge, raw, is_conn = _split_row(r, orig_layout)
            if is_conn:
                if orig_layout:
                    if edge != 3 or lane not in APPROACH_LANES:
                        continue
                    pe = raw - conn_len.get((edge, lane), 0.0)  # 进度 → 负里程
                else:
                    if edge != MERGE_TO or lane != MERGE_LANE:
                        continue
                    pe = raw
                if pe >= -ZIP_APPROACH_ZONE:
                    queue.append((-pe, vid, lane, pe, sp or 0.0))
                continue
            pe = raw
            if pe < 0.0 or sp is None:
                continue
            edge_n[edge] += 1
            edge_v[edge] += sp
            if sp < HALT_SPEED:
                edge_halt[edge] += 1
            if edge == 3:
                if pe >= APPROACH_POS_M:
                    approach.append((vid, lane, sp))
                    end_v.append(sp)
                if lane in APPROACH_LANES and (rl3 - pe) <= ZIP_APPROACH_ZONE:
                    queue.append(((rl3 - pe) + conn_len.get((3, lane), 0.0), vid, lane, pe, sp))
            elif edge == MERGE_TO and lane == MERGE_LANE and pe <= ZIP_APPROACH_ZONE:
                queue.append((-pe, vid, lane, pe, sp))
            if edge == MERGE_TO:
                n4 += 1
                e4_v.append(sp)
                if sp < HALT_SPEED:
                    h4 += 1

        # Q2 并道等待 + 连续停驶段
        for (vid, lane, sp) in approach:
            ap_n += 1
            ap_speed.append(sp)
            cell = ap_lane[lane]
            cell[0] += 1
            st = open_run.get(vid)
            if sp < HALT_SPEED:
                ap_halt += 1
                cell[1] += 1
                if st is None:
                    open_run[vid] = {"t0": t, "t_last": t, "lane": lane}
                else:
                    st["t_last"] = t
            elif st is not None:
                run_dur.append(st["t_last"] - st["t0"] + DT)
                run_lane[st["lane"]] += 1
                del open_run[vid]

        # Q3 下游回压
        e4_cnt.append(n4)
        e4_halt.append(h4)
        if end_v:
            e3end.extend(end_v)
            couple.append((h4, sum(end_v) / len(end_v)))

        # Q4 合流队列重建：按 s 升序取相邻对（源码 `entries.windows(2)`）
        queue.sort(key=lambda z: (z[0], z[1]))
        for i in range(1, len(queue)):
            s_pred, _vp, _lp, _pp, sp_pred = queue[i - 1]
            s_ego, _ve, lane_e, pe_e, sp_e = queue[i]
            if s_ego <= s_pred:
                continue
            # `cap_zip` → `follow_speed_for(v.pos, ..)`：入口区用 `entry_gap_extra`，其余 `min_gap_extra`
            extra = ENTRY_GAP_EXTRA if pe_e < ENTRY_ZONE else MIN_GAP_EXTRA
            required = ZIP_EXTRA_GAP + MIN_GAP + extra
            obs = (s_ego - s_pred) - CAR_LEN  # 减半车长之和
            gap = obs - ZIP_EXTRA_GAP  # 源码 `zipper_constraints` 交给跟驰的 gap
            v_ours = _follow(sp_e, gap, sp_pred, extra, DT)
            v_src = _follow(sp_e, gap, sp_pred, 0.0, DT)  # 源码口径 = 只减 minGap（extra 计 0）
            q4_n += 1
            q4_extra[extra] += 1
            q4_req[required] += 1
            q4_obs.append(obs)
            dv = v_src - v_ours
            if dv > 0.05:
                q4_dv.append(dv)
                q4_lane[lane_e] += 1

    for st in open_run.values():
        run_dur.append(st["t_last"] - st["t0"] + DT)
        run_lane[st["lane"]] += 1

    hi = [v for (h, v) in couple if h >= QUEUE_EDGE4_HALT]
    lo = [v for (h, v) in couple if h < QUEUE_EDGE4_HALT]
    return {
        "span_s": (rows[0][0], rows[-1][0]), "n_rows": len(rows),
        "conn_rows": conn_rows, "conn_share": _share(conn_rows, len(rows)),
        "n_frames": len(times), "orig_layout": orig_layout,
        "geom": {"road_len": {e: round(v, 3) for e, v in sorted(road_len.items())},
                 "conn_len": {f"{a}->{b}": round(v, 4) for (a, b), v in sorted(conn_len.items())}},
        "q1": {"flow34": flows[MERGE_TO]["veh_h"], "flow12": flows[1]["veh_h"],
               "flow52": flows[5]["veh_h"], "flow_into2": flows[2]["veh_h"],
               "pass_through": (flows[MERGE_TO]["veh_h"] / flows[2]["veh_h"]
                                if flows[2]["veh_h"] else None),
               "n34": flows[MERGE_TO]["n"], "conn_n": len(conn_dwell),
               "conn_p50": _q(conn_dwell, 0.50), "conn_p95": _q(conn_dwell, 0.95),
               "conn_max": conn_dwell[-1] if conn_dwell else None},
        "q2": {"samples": ap_n, "halt": ap_halt, "halt_share": _share(ap_halt, ap_n),
               "lane": {k: tuple(v) for k, v in sorted(ap_lane.items())},
               "speed_p5": _q(ap_speed, 0.05), "speed_p50": _q(ap_speed, 0.50),
               "runs": len(run_dur), "run_p50": _q(run_dur, 0.50),
               "run_p95": _q(run_dur, 0.95),
               "run_max": max(run_dur) if run_dur else None,
               "run_ge2s": _share(sum(1 for d in run_dur if d >= 2.0 - 1e-9), len(run_dur)),
               "run_lane": dict(sorted(run_lane.items()))},
        "q3": {"count_p50": _q([float(c) for c in e4_cnt], 0.50),
               "count_p95": _q([float(c) for c in e4_cnt], 0.95),
               "count_max": float(max(e4_cnt)) if e4_cnt else None,
               "halt_p50": _q([float(c) for c in e4_halt], 0.50),
               "halt_p95": _q([float(c) for c in e4_halt], 0.95),
               "v_p5": _q(e4_v, 0.05), "v50": _q(e4_v, 0.50), "v_p95": _q(e4_v, 0.95),
               "halt_share": _share(sum(e4_halt), len(e4_v)),
               "e3end_v50": _q(e3end, 0.50), "e3end_v_p5": _q(e3end, 0.05),
               "e3end_n": len(e3end),
               "couple_queue_v": _q(hi, 0.50), "couple_free_v": _q(lo, 0.50),
               "couple_dv": None if not hi or not lo else _q(hi, 0.50) - _q(lo, 0.50),
               "couple_frames": (len(hi), len(lo))},
        "q4": {"n": q4_n, "extra": dict(sorted(q4_extra.items())),
               "req": dict(sorted(q4_req.items())),
               "extra_low_share": _share(q4_extra.get(ENTRY_GAP_EXTRA, 0), q4_n),
               "req_mean": (sum(r * c for r, c in q4_req.items()) / q4_n) if q4_n else None,
               "obs_p5": _q(q4_obs, 0.05), "obs_p50": _q(q4_obs, 0.50),
               "obs_p95": _q(q4_obs, 0.95),
               "dv_p50": _q(q4_dv, 0.50), "dv_p95": _q(q4_dv, 0.95),
               "eff": _share(len(q4_dv), q4_n),
               "eff_lane": dict(sorted(q4_lane.items()))},
        "q5": {"frames": len(times),
               "n": {e: edge_n[e] for e in sorted(edge_n)},
               "count": {e: (edge_n[e] / len(times) if times else None) for e in sorted(edge_n)},
               "speed": {e: (edge_v[e] / edge_n[e] if edge_n[e] else None) for e in sorted(edge_n)},
               "halt_share": {e: _share(edge_halt[e], edge_n[e]) for e in sorted(edge_n)}},
        "warnings": warn,
    }


def gate0(ours: dict, orig: dict) -> dict:
    """按预注册判据算 Gate 0（spec §4）：三个缺口指数 + Q4 生效面 + 结论。"""
    g_wait = (ours["q2"]["halt_share"] or 0.0) - (orig["q2"]["halt_share"] or 0.0)
    f_o, f_r = ours["q1"]["flow34"], orig["q1"]["flow34"]
    g_pass = 1.0 - f_o / f_r if f_r else None
    v_o, v_r = ours["q3"]["v50"], orig["q3"]["v50"]
    g_back = max(0.0, 1.0 - v_o / v_r) if v_o and v_r else None
    known = {k: v for k, v in (("并道等待", g_wait), ("合流点通关", g_pass),
                               ("下游回压", g_back)) if v is not None}
    ranked = sorted(known.items(), key=lambda kv: -kv[1])
    main = ranked[0][0] if ranked else "无法判定"
    if len(ranked) > 1 and ranked[0][1] - ranked[1][1] < GATE_TIE:
        main = "分散"
    eff = ours["q4"]["eff"]
    eff_ok = eff is not None and 100.0 * eff >= GATE_EFF_MIN
    if not eff_ok:
        verdict = "收口（Q4 生效面 < 10%，5 m 双计不是缺口来源）"
    elif main in ("并道等待", "合流点通关"):
        verdict = "T-51B 开工"
    elif main == "下游回压":
        verdict = "收口（缺口落在下游回压 ⇒ 方向改为 edge4 通行能力）"
    else:
        verdict = "收口（缺口分散，开工要求缺口集中在等待/通关）"
    return {"g_wait": g_wait, "g_pass": g_pass, "g_back": g_back, "main": main,
            "eff": eff, "eff_ok": eff_ok, "verdict": verdict}


def report(label: str, st: dict) -> None:
    """打印一个生产者的四问明细与一行可复制的 `[label]` 摘要。"""
    g, q1, q2, q3, q4 = st["geom"], st["q1"], st["q2"], st["q3"], st["q4"]
    print(f"=== {label} ===")
    print(f"  span {st['span_s'][0]:g}..{st['span_s'][1]:g}s  rows={st['n_rows']}"
          f"  frames={st['n_frames']}  layout={'原版 socket' if st['orig_layout'] else '本实现'}"
          f"  conn_rows={st['conn_rows']} ({_pct(st['conn_share'])})")
    print(f"  反推几何: road_len={g['road_len']}")
    print(f"            conn_len={g['conn_len']}")
    for w in st["warnings"]:
        print(f"  [warn] {w}")
    print("Q1 合流点通关")
    print(f"  flow(3,4)={q1['flow34']:7.1f} veh/h   flow(1,2)={q1['flow12']:7.1f}"
          f"   flow(5,2)={q1['flow52']:7.1f}   [edge2 合计={q1['flow_into2']:.1f}"
          f" 通关率={_pct(q1['pass_through'])}]   窗口 {T0:g}-{T1:g}s  n34={q1['n34']}")
    print(f"  连接器(3→4) 占用: n={q1['conn_n']}  p50={_fmt(q1['conn_p50'])}s"
          f"  p95={_fmt(q1['conn_p95'])}s  max={_fmt(q1['conn_max'])}s")
    print("Q2 并道等待 (edge3, pos>=82 m, speed<0.5 m/s)")
    print(f"  停驶样本 {q2['halt']}/{q2['samples']} = {_pct(q2['halt_share'])}   "
          + "  ".join(f"3-{k}:{v[1]}/{v[0]} ({_pct(_share(v[1], v[0]))})"
                      for k, v in q2["lane"].items()))
    print(f"  approach 速度 p5/p50 = {_fmt(q2['speed_p5'])}/{_fmt(q2['speed_p50'])} m/s")
    print(f"  连续停驶段 n={q2['runs']}  p50={_fmt(q2['run_p50'])}s  p95={_fmt(q2['run_p95'])}s"
          f"  max={_fmt(q2['run_max'])}s  >=2s 占比={_pct(q2['run_ge2s'])}"
          f"  按车道={ {f'3-{k}': v for k, v in q2['run_lane'].items()} }")
    print("Q3 下游回压 (edge4)")
    dens95 = None if q3["count_p95"] is None else q3["count_p95"] / EDGE4_LEN_M * 100.0
    print(f"  每帧车辆数 p50/p95/max = {_fmt(q3['count_p50'])}/{_fmt(q3['count_p95'])}/"
          f"{_fmt(q3['count_max'])}   密度 p95={_fmt(dens95)} 车/100m")
    print(f"  每帧慢车数 p50/p95 = {_fmt(q3['halt_p50'])}/{_fmt(q3['halt_p95'])}"
          f"   速度 p5/p50/p95 = {_fmt(q3['v_p5'])}/{_fmt(q3['v50'])}/{_fmt(q3['v_p95'])} m/s"
          f"   慢车占比={_pct(q3['halt_share'])}")
    print(f"  edge3 末端(>=82 m): n={q3['e3end_n']}  速度 p5/p50 = {_fmt(q3['e3end_v_p5'])}/"
          f"{_fmt(q3['e3end_v50'])} m/s")
    print(f"  回压耦合: edge4 慢车>={QUEUE_EDGE4_HALT} 的帧 edge3 末端均速 "
          f"{_fmt(q3['couple_queue_v'])} vs 其余帧 {_fmt(q3['couple_free_v'])}"
          f"  => Δ={_fmt(q3['couple_dv'])} m/s  (帧数 {q3['couple_frames'][0]}/"
          f"{q3['couple_frames'][1]})"
          + ("  ⇒ **edge4 无排队帧，回压不成立**" if q3["couple_frames"][0] == 0 else ""))
    print("Q4 5 m 双计在运行时的生效面")
    print(f"  合流约束候选样本 n={q4['n']}   "
          + "  ".join(f"gap_extra={k:g}: {v} ({_pct(_share(v, q4['n']))})"
                      for k, v in q4["extra"].items()))
    print("  净要求间距分布: " + "  ".join(f"{k:g} m: {_pct(_share(v, q4['n']))}"
                                          for k, v in q4["req"].items())
          + f"   均值={_fmt(q4['req_mean'])} m   源码={SRC_NET_GAP:g} m")
    print(f"  观测净间距 p5/p50/p95 = {_fmt(q4['obs_p5'])}/{_fmt(q4['obs_p50'])}/"
          f"{_fmt(q4['obs_p95'])} m")
    print(f"  生效面（两套口径复刻跟驰算出的速度差 >0.05 m/s，精确）= {_pct(q4['eff'])}"
          f"   Δv p50/p95={_fmt(q4['dv_p50'])}/{_fmt(q4['dv_p95'])} m/s"
          f"   按车道={ {f'3-{k}': v for k, v in q4['eff_lane'].items()} }")
    print(f"  [{label}] flow34={q1['flow34']:.0f} conn_p50={_fmt(q1['conn_p50'])}"
          f" conn_p95={_fmt(q1['conn_p95'])} wait_halt={_pct(q2['halt_share'])}"
          f" wait_p95={_fmt(q2['run_p95'])} e4_p95={_fmt(q3['count_p95'])}"
          f" e4_v50={_fmt(q3['v50'])} e3end_v50={_fmt(q3['e3end_v50'])} q4_eff={_pct(q4['eff'])}")
    q5 = st["q5"]
    print(f"Q5 逐边密度-速度（连接器样本剔除；帧均车数 = 样本数 / 窗口 {q5['frames']} 帧）")
    for e in sorted(q5["n"]):
        print(f"  edge{e}: 帧均车数={_fmt(q5['count'][e])}  均速={_fmt(q5['speed'][e])} m/s"
              f"  停驶={_pct(q5['halt_share'][e])}  样本={q5['n'][e]}")


def _split_arg(arg: str) -> tuple[str, str]:
    """把 `path:label` 拆成 `(path, label)`；不像 label 时原样返回并给空 label。

    路径本身存在的**整体**优先（评审 S6：`D:\\tmp` 曾被当成 `path=D` + `label=\\tmp`）。
    """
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
    """命令行入口；返回进程退出码（0 跑通 / 1 空轨迹 / 2 读不到 / 3 缺必需列）。"""
    ap = argparse.ArgumentParser(
        description="合流区通行能力会计探针（只读，两侧同口径并排）",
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
            # 没有位置列时 `raw` 恒 0 ⇒ road_len/conn_len 全空、Q4 恒 n/a，不伪造数字但必须报错
            print(f"{label}: {path} 表头缺位置列（`pos` 或 `position` 至少其一；"
                  f"现有列={head}）", file=sys.stderr)
            return 3
        if len(pos_cols) > 1:
            # 两列同时存在时布局判定会静默按原版读、`pos` 被忽略（评审 F6）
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
        print("=== 四问并排（本实现 vs 原版，同口径）===")
        tbl = [
            ("Q1 flow(3,4) veh/h", f"{ours['q1']['flow34']:.0f}",
             f"{orig['q1']['flow34']:.0f}", " / ".join(f"{v:.0f}" for v in SPEC_REF["flow34"])),
            ("Q1 flow(1,2) veh/h", f"{ours['q1']['flow12']:.0f}",
             f"{orig['q1']['flow12']:.0f}", " / ".join(f"{v:.0f}" for v in SPEC_REF["flow12"])),
            ("Q1 flow(5,2) veh/h", f"{ours['q1']['flow52']:.0f}",
             f"{orig['q1']['flow52']:.0f}", " / ".join(f"{v:.0f}" for v in SPEC_REF["flow52"])),
            ("Q1 conn(3→4) p50 s", _fmt(ours["q1"]["conn_p50"]),
             _fmt(orig["q1"]["conn_p50"]), "-"),
            ("Q1 conn(3→4) p95 s", _fmt(ours["q1"]["conn_p95"]),
             _fmt(orig["q1"]["conn_p95"]), "-"),
            ("Q1 通关率(3,4)/(·,2)", _pct(ours["q1"]["pass_through"]),
             _pct(orig["q1"]["pass_through"]), "-"),
            ("Q2 wait halt %", _pct(ours["q2"]["halt_share"]),
             _pct(orig["q2"]["halt_share"]), "-"),
            ("Q2 wait run p95 s", _fmt(ours["q2"]["run_p95"]),
             _fmt(orig["q2"]["run_p95"]), "-"),
            ("Q3 e4 count p95", _fmt(ours["q3"]["count_p95"]),
             _fmt(orig["q3"]["count_p95"]), "-"),
            ("Q3 e4 halt p95", _fmt(ours["q3"]["halt_p95"]),
             _fmt(orig["q3"]["halt_p95"]), "-"),
            ("Q3 e4 v50 m/s", _fmt(ours["q3"]["v50"]), _fmt(orig["q3"]["v50"]), "-"),
            ("Q3 e3end v50 m/s", _fmt(ours["q3"]["e3end_v50"]),
             _fmt(orig["q3"]["e3end_v50"]), "-"),
            ("Q3 dv_end m/s", _fmt(ours["q3"]["couple_dv"]),
             _fmt(orig["q3"]["couple_dv"]), "-"),
            ("Q4 q4_eff %", _pct(ours["q4"]["eff"]), _pct(orig["q4"]["eff"]), "-"),
        ]
        w = max(len(r[0]) for r in tbl)
        head = (f"{'metric':{w}s} {stats[0][0]:>12s} {stats[1][0]:>12s}"
                f" {'spec§3(ours/orig)':>18s}")
        print(head)
        print("-" * len(head))
        for name, a, b, ref in tbl:
            print(f"{name:{w}s} {a:>12s} {b:>12s} {ref:>18s}")
        print(f"[gate0] q4_eff={_pct(gt['eff'])} (>= {GATE_EFF_MIN:g}% "
              f"{'✓' if gt['eff_ok'] else '✗'})  G_wait={gt['g_wait']:.3f}"
              f"  G_pass={_fmt(gt['g_pass'], 3)}  G_back={_fmt(gt['g_back'], 3)}"
              f"  主缺口={gt['main']}  => {gt['verdict']}")
        # Q5 并排：批次 51A「同密度下各边更慢 / 匝道车数 1.73×」那张表的机械产出
        print("=== Q5 逐边密度-速度并排（帧均车数 / 均速 m/s / 停驶%）===")
        a, b = stats[0][0], stats[1][0]
        q5o, q5r = ours["q5"], orig["q5"]
        print(f"{'edge':6s} {'帧均车数':>20s} {'均速 m/s':>20s} {'停驶%':>18s}")
        print(f"{'':6s} {a:>9s} {'vs':>3s} {b:>6s}  {a:>9s} {'vs':>3s} {b:>6s}"
              f"  {a:>7s} {'vs':>3s} {b:>5s}")
        for e in sorted(set(q5o["n"]) | set(q5r["n"])):
            co, cr = q5o["count"].get(e), q5r["count"].get(e)
            so, sr = q5o["speed"].get(e), q5r["speed"].get(e)
            ho, hr = q5o["halt_share"].get(e), q5r["halt_share"].get(e)
            print(f"edge{e:<2d} {_fmt(co):>9s} {'vs':>3s} {_fmt(cr):>6s}"
                  f"  {_fmt(so):>9s} {'vs':>3s} {_fmt(sr):>6s}"
                  f"  {_pct(ho):>7s} {'vs':>3s} {_pct(hr):>5s}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
