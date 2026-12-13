#!/usr/bin/env python
"""连接器车「首次被压到 0」的触发点探针（T-61A，只读）。

对每条轨迹找出**停驶起点**（连续停驶段的第一帧 `speed < 0.1`），在停驶首帧及其前 1–3 帧上
取逐步状态（`speed` / `Δspeed` / `own_gap` / `zip_gap` / 转移位置 `D` / 同 lane 与跨 lane
前车的距离与速度），并按 `DEV_LOG.md`〈批次 60〉§60.4 的预注册规则分类：
`step`（一步突降到 0）vs `gradual`（渐进跟驰减速）vs `creep` / `entered_stopped` /
`short_window`（不可分类项，单列计数）。

判据（先落盘后测量，见 `.scratch/batch61-t61a/spec.md` §6）：

* **Gate 0**：`ORIG` 连接器停驶起点 ≥ 100 次；`Z5G5` / `Z5G0` 连接器内起点 ≈ 0
  （批次 60 实测 0 / 0）—— 两列给出大量连接器起点 ⇒ 相位判据坏了，结论作废。
* **判据 A**：`step ∧ far` 占 `step + gradual + creep` ≥ 50% ⇒ 源码嫌疑表
  （`getNextSpeed()` 遗留 0 / `intersectionVehicleNum` 的 `nextSpeed` 初值 0 / 准入硬门）。
* **判据 B**：< 50% ⇒ 回跟驰/队列口径，**不得再改 zipper 间距**。
* **判据 C**：`entered_stopped + short_window` 占全部起点 ≥ 50% ⇒ 触发点在连接器**上游**。
* **样本不足**：分母 `step + gradual + creep < 30` ⇒ 判「触发点无法从轨迹侧定位」。

坐标口径（两侧各自判，不共用列 —— `CODE_WIKI.md` §8.2 / §8.3）
------------------------------------------------------------
统一用 `D` = **到合流点（连接器末端）的剩余距离**（与 `sim.rs::zipper_constraints` 的 `s` 同量）：

    连接器相位: 本实现 `D = -pos`；原版 `D = conn_len - position`
    路段相位  : `D = (road_len - pos) + conn_len`

前车缺口一律 `D_me - D_pred - 0.5*(L_me + L_pred)`（`L` = 车长，XML 5.0 m）；
跨 lane 缺口再减 `ZIP_EXTRA_GAP = 5.0`（源码事实，`LS_ZIP_GAP` 默认 5.0）。

连接器归属：本实现 `pos < 0`（`from_edge/from_lane` = 上一个路段相位样本的 `edge/lane`）；
原版 `is_transfer == 1`（`from_edge/from_lane` = CSV 自带的 `edge/lane`）。

`conn_len` **从数据自标定**（XML 属性与运行时几何口径不同：`5→2` 属性 40.27、运行时 39.525771）：
本实现用「路段 → 连接器」转移、原版用「连接器 → 路段」转移，各取中位数；样本 < 5 回落 XML 属性值并打 `[warn]`。

Usage
-----
    python tools/conn_stop_onset.py runs/orig_sock_highM/traj.csv --label ORIG
    python tools/conn_stop_onset.py runs/b37_stopped_hold.csv --label Z5G5
    python tools/conn_stop_onset.py <csv> --pin 12_3_1,845.2      # 单点状态复现

退出码：`0` 正常 / `1` 空轨迹或读不到 / `3` 表头缺列（无位置列或两列并存）。
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import statistics
import sys
from array import array
from collections import defaultdict

# ---- 分类阈值（spec §5 / §6；改这里等于改预注册）-----------------------------
DT = 0.1
V_HALT = 0.1  # 停驶判定（与 flow_compare / stop_dwell 同口径）
V_MOVING = 0.5  # 「停之前在走」的最低速
DECEL_MIN = 0.3  # 上一步已减速 ≥ 0.3 m/s（≈3 m/s²）⇒ 渐进
ZIP_EXTRA = 5.0  # ZIP_EXTRA_GAP（源码事实）
FAR_M = 5.0  # 「前车很远」：缺口 ≥ 一个车长
FAR_SENSITIVITY = (2.0, 5.0, 10.0)
GATE0_MIN_ONSETS = 100
GATE_MIN_DENOM = 30
GATE_SHARE = 0.50

# ---- 路网常量 ---------------------------------------------------------------
MERGE_M = 30.0  # 合流进口带 = edge3 最后 30 m（ZIP_APPROACH_ZONE 标定项）
VEH_LEN = 5.0  # XML vehicleProperty id=3 length="5.0"（6 个 carInput 同一车型）
# 内置折线长表（2 点直线段 = 两点距离，与 geom::lane_polyline_len 同式；XML 缺失时用）
ROAD_LEN = {1: 209.232535, 2: 112.540000, 3: 112.340003, 4: 300.0, 5: 150.0}
# 连接器表 (from_edge, from_lane) -> (to_edge, to_lane)：`bin/parse_diag.rs` 实测 9 条
CONNECTORS = {
    (3, 1): (4, 1), (3, 2): (4, 2), (3, 3): (4, 2),
    (5, 1): (2, 3), (1, 1): (2, 1), (1, 2): (2, 2),
    (2, 1): (3, 1), (2, 2): (3, 2), (2, 3): (3, 3),
}
# 合流组：本路网唯一合流点 (to_edge=4, to_lane=2)，进口 (3,2) / (3,3)
MERGES = {(4, 2): [(3, 2), (3, 3)]}
# XML length 属性（仅 conn_len 自标定失败时回落）
CONN_LEN_XML = {
    (3, 1): 30.07, (3, 2): 30.07, (3, 3): 30.29, (5, 1): 40.27,
    (1, 1): 20.33, (1, 2): 20.32, (2, 1): 14.01, (2, 2): 14.00, (2, 3): 14.00,
}


def _polyline_len(geom: str) -> float | None:
    """`geom="[x,y,z;x,y,z]"` → 折线长（与 `geom::lane_polyline_len` 同式）。"""
    pts = []
    for part in geom.strip().strip("[]").split(";"):
        nums = part.strip().strip("[]").split(",")
        if len(nums) < 2:
            continue
        try:
            pts.append((float(nums[0]), float(nums[1])))
        except ValueError:
            continue
    if len(pts) < 2:
        return None
    return sum(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:]))


def road_lengths_from_net(path: str) -> dict[int, float]:
    """从路网 XML 读各 `<route>` 的几何折线长（读不到返回空 dict）。"""
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError:
        return {}
    out: dict[int, float] = {}
    for m in re.finditer(r'<route\s+roadNo="(\d+)"[^>]*?\sgeom="([^"]*)"', text):
        ln = _polyline_len(m.group(2))
        if ln is not None:
            out[int(m.group(1))] = ln
    return out


class Track:
    """一辆车的紧凑时序（并行 `array`，180 万行也不会撑爆内存）。"""

    __slots__ = ("t", "speed", "p", "edge", "lane", "conn", "fedge", "flane")

    def __init__(self) -> None:
        self.t = array("d")
        self.speed = array("d")
        self.p = array("d")
        self.edge = array("i")
        self.lane = array("i")
        self.conn = array("b")  # 1 = 连接器相位
        self.fedge = array("i")  # 该样本所属连接器的 from_edge
        self.flane = array("i")


def read_all(path: str) -> tuple[dict[str, Track], dict, float]:
    """读整条轨迹（**保留全部样本**）→ (per-vehicle Track, 表头映射, 时间步长)。"""
    tracks: dict[str, Track] = {}
    ts: list[float] = []
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        reader = csv.reader(fh)
        try:
            header = next(reader)
        except StopIteration:
            return {}, {"orig": False}, DT  # 空文件 ⇒ 调用方按「无数据」处理（exit 1）
        hm = _header_map(header)
        i = hm["idx"]
        need = hm["need"]
        last_road: dict[str, tuple[int, int]] = {}
        for row in reader:
            if len(row) <= need:
                continue
            try:
                t = float(row[i["t"]])
                sp = float(row[i["speed"]])
                p = float(row[i["p"]])
                edge = int(row[i["edge"]])
                lane = int(row[i["lane"]])
            except (ValueError, IndexError):
                continue
            vid = row[i["vid"]]
            if hm["orig"]:
                try:
                    on_conn = int(row[i["tr"]]) == 1
                except (ValueError, IndexError):
                    continue
                fe, fl = (edge, lane) if on_conn else (-1, -1)
            else:
                on_conn = p < 0.0
                if on_conn:
                    fe, fl = last_road.get(vid, (-1, -1))
                else:
                    last_road[vid] = (edge, lane)
                    fe, fl = -1, -1
            tr = tracks.get(vid)
            if tr is None:
                tr = tracks[vid] = Track()
            tr.t.append(t)
            tr.speed.append(sp)
            tr.p.append(p)
            tr.edge.append(edge)
            tr.lane.append(lane)
            tr.conn.append(1 if on_conn else 0)
            tr.fedge.append(fe)
            tr.flane.append(fl)
            ts.append(t)
    if not ts:
        return {}, {"orig": hm["orig"]}, DT
    ts.sort()
    diffs = [b - a for a, b in zip(ts, ts[1:]) if b - a > 1e-9]
    return tracks, {"orig": hm["orig"]}, round(statistics.median(diffs) if diffs else DT, 6)


def _header_map(header: list[str]) -> dict:
    """表头自适应 → 列索引；缺列或位置列不唯一都抛 `ValueError`（调用方折成 exit 3）。"""
    cols = {n.strip(): i for i, n in enumerate(header)}
    need_cols = ("sim_time", "vehicle_id", "speed", "edge", "lane")
    missing = [c for c in need_cols if c not in cols]
    if missing:
        raise ValueError("表头缺列：" + " / ".join(missing))
    has_pos = "pos" in cols
    has_orig = "position" in cols and "is_transfer" in cols
    if has_pos == has_orig:
        raise ValueError("位置列不唯一：需要 `pos`（本实现）或 `position`+`is_transfer`（原版）之一")
    idx = {"t": cols["sim_time"], "vid": cols["vehicle_id"], "speed": cols["speed"],
           "edge": cols["edge"], "lane": cols["lane"],
           "p": cols["pos"] if has_pos else cols["position"],
           "tr": None if has_pos else cols["is_transfer"]}
    return {"idx": idx, "orig": not has_pos, "need": max(v for v in idx.values() if v is not None)}


def infer_conn_len(path: str, orig: bool, road_len: dict[int, float], dt: float) -> dict:
    """从数据自标定连接器长度 → {(from_edge, from_lane): (中位数, 样本数, 来源)}。

    本实现「路段 → 连接器」：`conn_len = speed*dt - (road_len - pos_prev) - pos_next`（`pos_next < 0`）；
    原版「连接器 → 路段」：`conn_len = position_prev + speed*dt - position_next`。
    两式都是同一步内的位移守恒，不依赖 XML 属性值。
    """
    samples: dict[tuple[int, int], list[float]] = defaultdict(list)
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        reader = csv.reader(fh)
        hm = _header_map(next(reader))
        i, need = hm["idx"], hm["need"]
        prev: dict[str, tuple[int, int, float, bool]] = {}
        for row in reader:
            if len(row) <= need:
                continue
            try:
                vid = row[i["vid"]]
                sp = float(row[i["speed"]])
                p = float(row[i["p"]])
                edge = int(row[i["edge"]])
                lane = int(row[i["lane"]])
                on_conn = (int(row[i["tr"]]) == 1) if hm["orig"] else (p < 0.0)
            except (ValueError, IndexError):
                continue
            pr = prev.get(vid)
            prev[vid] = (edge, lane, p, on_conn)
            if pr is None:
                continue
            p_edge, p_lane, p_pos, p_on = pr
            if orig:
                if p_on and not on_conn:
                    samples[(p_edge, p_lane)].append(p_pos + sp * dt - p)
            elif (not p_on) and on_conn:
                rl = road_len.get(p_edge, ROAD_LEN.get(p_edge, 0.0))
                samples[(p_edge, p_lane)].append(sp * dt - (rl - p_pos) - p)
    out = {}
    for key, vals in samples.items():
        good = [v for v in vals if 0.0 < v < 200.0]
        if len(good) >= 5:
            out[key] = (statistics.median(good), len(good), "data")
        else:
            out[key] = (CONN_LEN_XML.get(key, 0.0), len(good), "xml-fallback")
    return out


def conn_len_of(clen: dict, key: tuple[int, int]) -> float:
    return clen.get(key, (CONN_LEN_XML.get(key, 0.0), 0, "xml-fallback"))[0]


def dist_to_merge(tr: Track, idx: int, orig: bool, clen: dict, road_len: dict[int, float],
                  to_edge: int, to_lane: int) -> float:
    """到合流点（连接器末端）的剩余距离 `D`（与 `zipper_constraints` 的 `s` 同量）。

    * 连接器相位：本实现 `-pos`、原版 `conn_len - position`；
    * 合流**下游**车道上（`(edge,lane) == 合流点`）：`-pos`（合流点就是该路段起点）；
    * 合流**进口**车道上：`(road_len - pos) + conn_len`。
    """
    p = tr.p[idx]
    if tr.conn[idx]:
        klen = conn_len_of(clen, (tr.fedge[idx], tr.flane[idx]))
        return -p if not orig else (klen - p)
    e, l = tr.edge[idx], tr.lane[idx]
    if (e, l) == (to_edge, to_lane):
        return -p
    rl = road_len.get(e, ROAD_LEN.get(e, 0.0))
    return (rl - p) + conn_len_of(clen, (e, l))


def classify(speeds: list[float]) -> str:
    """spec §5 的互斥穷尽规则（`speeds` 按时间升序，末项 = 停驶首帧）。"""
    if len(speeds) < 2 or speeds[-2] < V_HALT:
        return "entered_stopped"  # 进连接器首帧即停（窗内没有「在走」的前序帧）
    if len(speeds) < 3:
        return "short_window"
    v1, v2 = speeds[-2], speeds[-3]
    if v1 < V_MOVING:
        return "creep"
    return "gradual" if v2 - v1 >= DECEL_MIN else "step"


def frame_at(tracks: dict[str, Track], t: float, dt: float) -> list[tuple[str, int]]:
    """取时刻 `t` 的全部 `(vid, 行号)`（按步长对齐；无样本返回空）。

    **容差 = dt/2**（不是精确相等）：原版 CSV 的 `sim_time` 带 ±1e-4 的浮点抖动
    （实测 `2048.1001` / `2048.3999`），按 `1e-6` 精确匹配会漏掉同一帧约 **22%** 的车辆，
    把真实前车判成「不存在」（批次 62 实测，见 `DEV_LOG.md`〈批次 62〉§62.1）。
    样本间距恒 ≥ dt ⇒ 最近样本唯一，dt/2 容差不会跨帧误配。
    """
    out = []
    for vid, tr in tracks.items():
        j = _nearest_index(tr, round(t, 3), dt / 2.0)
        if j is not None:
            out.append((vid, j))
    return out


def _index_at(tr: Track, t: float, tol: float = 1e-6) -> int | None:
    """二分找**最近**样本；距离 ≤ `tol` 才算命中（默认精确口径，前车检索用 dt/2）。"""
    return _nearest_index(tr, t, tol)


def _nearest_index(tr: Track, t: float, tol: float) -> int | None:
    """二分插入点 + 比较左右候选，返回距离 ≤ `tol` 的最近样本行号（无则 `None`）。"""
    n = len(tr.t)
    if n == 0:
        return None
    lo, hi = 0, n - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if tr.t[mid] < t:
            lo = mid + 1
        else:
            hi = mid
    best: int | None = None
    for k in (lo - 1, lo):
        if 0 <= k < n and abs(tr.t[k] - t) <= tol:
            if best is None or abs(tr.t[k] - t) < abs(tr.t[best] - t):
                best = k
    return best


def leaders(tracks: dict[str, Track], vid: str, j: int, orig: bool, clen: dict,
            road_len: dict[int, float]) -> dict:
    """同一时刻的 own（同 lane / 同连接器）与 zip（跨 lane）前车及缺口。"""
    tr = tracks[vid]
    t = round(tr.t[j], 3)
    rows = [(v, k) for v, k in frame_at(tracks, t, DT) if v != vid]
    key = (tr.fedge[j], tr.flane[j]) if tr.conn[j] else (tr.edge[j], tr.lane[j])
    to_edge, to_lane = CONNECTORS.get(key, (4, 2)) if tr.conn[j] else (4, 2)
    d_me = dist_to_merge(tr, j, orig, clen, road_len, to_edge, to_lane)

    own = None  # (D, vid, speed)
    if tr.conn[j]:
        for v2, k2 in rows:  # 同一条连接器的前车（原版 transfer 分支只比同一个 nextConnection）
            o = tracks[v2]
            if not o.conn[k2] or (o.fedge[k2], o.flane[k2]) != key:
                continue
            d2 = dist_to_merge(o, k2, orig, clen, road_len, to_edge, to_lane)
            if d2 < d_me and (own is None or d2 > own[0]):
                own = (d2, v2, o.speed[k2])
        if own is None:  # 退到下游车道第一辆
            for v2, k2 in rows:
                o = tracks[v2]
                if o.conn[k2] or o.edge[k2] != to_edge or o.lane[k2] != to_lane or o.p[k2] < 0.0:
                    continue
                d2 = dist_to_merge(o, k2, orig, clen, road_len, to_edge, to_lane)
                if own is None or d2 > own[0]:
                    own = (d2, v2, o.speed[k2])
    else:
        e, l = tr.edge[j], tr.lane[j]
        for v2, k2 in rows:
            o = tracks[v2]
            if o.conn[k2] or o.edge[k2] != e or o.lane[k2] != l or o.p[k2] < tr.p[j]:
                continue
            d2 = dist_to_merge(o, k2, orig, clen, road_len, to_edge, to_lane)
            if own is None or d2 < own[0]:
                own = (d2, v2, o.speed[k2])

    zipped = None
    peers = [x for x in MERGES.get((to_edge, to_lane), []) if x != key]
    for v2, k2 in rows:
        o = tracks[v2]
        ok = ((o.fedge[k2], o.flane[k2]) in peers) if o.conn[k2] else (
            (o.edge[k2], o.lane[k2]) in peers and o.p[k2] >= 0.0)
        if not ok:
            continue
        d2 = dist_to_merge(o, k2, orig, clen, road_len, to_edge, to_lane)
        if d2 < d_me and (zipped is None or d2 > zipped[0]):
            zipped = (d2, v2, o.speed[k2])

    def gap(x: float | None, extra: float = 0.0) -> float | None:
        return None if x is None else (d_me - x) - VEH_LEN - extra

    g_own, g_zip = gap(own[0] if own else None), gap(zipped[0] if zipped else None, ZIP_EXTRA)
    cands = [g for g in (g_own, g_zip) if g is not None]
    return {"own": (own, g_own), "zip": (zipped, g_zip), "min_gap": min(cands) if cands else None}


def window_speeds(tr: Track, j: int, zone: str, road_len: dict[int, float]) -> list[float] | None:
    """`j` 及前 1–3 帧的速度；**在区段入口处截断**（进区段首帧即停 ⇒ 窗只有 1 项）。

    截断而不是丢窗：`classify` 用 `len < 2` 判 `entered_stopped`——那正是「触发点不在本区段」。
    """
    out: list[float] = []
    for k in range(j - 3, j + 1):
        if k < 0:
            if k == j:
                return None
            continue
        if zone == "merge_band":
            rl3 = road_len.get(3, ROAD_LEN[3])
            if not (tr.edge[k] == 3 and rl3 - MERGE_M <= tr.p[k] <= rl3 + 1.0):
                if k == j:
                    return None
                break  # 入口截断
        elif not tr.conn[k]:
            if k == j:
                return None
            break  # 入口截断
        out.append(tr.speed[k])
    return out


def onsets_of(tracks: dict[str, Track], zone: str, road_len: dict[int, float]) -> list[tuple[str, int]]:
    """停驶起点 = (vid, 行号)：`speed < 0.1` 且前一帧不满足（且前一帧在同一区段内）。"""
    out: list[tuple[str, int]] = []
    rl3 = road_len.get(3, ROAD_LEN[3])
    for vid, tr in tracks.items():
        halted = False
        for j in range(len(tr.t)):
            if zone == "connector":
                in_zone = bool(tr.conn[j])
            else:
                in_zone = tr.edge[j] == 3 and rl3 - MERGE_M <= tr.p[j] <= rl3 + 1.0
            if not in_zone:
                halted = False
                continue
            now = tr.speed[j] < V_HALT
            if now and not halted:
                out.append((vid, j))
            halted = now
    return out


def report_zone(title: str, tracks: dict[str, Track], onsets: list[tuple[str, int]], zone: str,
                orig: bool, clen: dict, road_len: dict[int, float]) -> dict[str, int]:
    """逐起点取窗 → 分类 → 统计；打印判据与缺口分布。"""
    counts: dict[str, int] = defaultdict(int)
    far_hits = {f: 0 for f in FAR_SENSITIVITY}
    none_hits = 0
    near_hits = 0
    gaps: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    binding: dict[str, int] = defaultdict(int)  # 该类里「zip 缺口 = 约束缺口」的计数
    for vid, j in onsets:
        tr = tracks[vid]
        speeds = window_speeds(tr, j, zone, road_len)
        if speeds is None:
            counts["short_window"] += 1
            continue
        cls = classify(speeds)
        counts[cls] += 1
        if cls in ("step", "gradual", "creep"):
            lead = leaders(tracks, vid, j, orig, clen, road_len)
            gap = lead["min_gap"]
            g_own, g_zip = lead["own"][1], lead["zip"][1]
            if g_own is not None:
                gaps[cls]["own"].append(g_own)
            if g_zip is not None:
                gaps[cls]["zip"].append(g_zip)
            if g_zip is not None and (g_own is None or g_zip <= g_own):
                binding[cls] += 1
            if gap is None:
                none_hits += 1
            for f in FAR_SENSITIVITY:
                if gap is not None and gap >= f:
                    far_hits[f] += 1
            if cls == "step" and gap is not None and gap < FAR_M:
                near_hits += 1
    total = sum(counts.values())
    print(f"  [{title}] 停驶起点 {total} 次")
    if not total:
        return counts
    for cls in ("step", "gradual", "creep", "entered_stopped", "short_window"):
        if counts.get(cls):
            print(f"    {cls:16s} {counts[cls]:5d}  {100.0 * counts[cls] / total:5.1f}%")
    for cls in ("step", "gradual", "creep"):
        if not gaps[cls]:
            continue
        parts = []
        for kind in ("own", "zip"):
            vals = sorted(gaps[cls].get(kind, []))
            if vals:
                q = lambda p: vals[min(len(vals) - 1, int(len(vals) * p))]
                parts.append(f"{kind}(n={len(vals)}) p50={q(0.5):6.2f} p90={q(0.9):6.2f} "
                             f"min={vals[0]:6.2f} max={vals[-1]:6.2f}")
        print(f"    {cls} 缺口分布：" + " | ".join(parts)
              + f" | zip 是约束缺口 {binding[cls]}/{counts[cls]}")
    denom = counts.get("step", 0) + counts.get("gradual", 0) + counts.get("creep", 0)
    print(f"    分母 step+gradual+creep = {denom}")
    if denom:
        print(f"    step_far(FAR={FAR_M:.0f}m) {far_hits[FAR_M]:5d} = {100.0 * far_hits[FAR_M] / denom:5.1f}%"
              f"  |  gradual {counts.get('gradual', 0):5d} = {100.0 * counts.get('gradual', 0) / denom:5.1f}%"
              f"  |  step 但前车近 {near_hits}")
        for f in FAR_SENSITIVITY:
            print(f"      敏感性 FAR={f:.0f}m → step_far 占比 {100.0 * far_hits[f] / denom:5.1f}%")
    unexpl = counts.get("entered_stopped", 0) + counts.get("short_window", 0)
    print(f"    不可分类(entered_stopped+short_window) = {unexpl} / {total} = {100.0 * unexpl / total:5.1f}%"
          f"   |  step∧gradual 里无任何前车 {none_hits}")
    if unexpl / total >= GATE_SHARE:
        print("    ⇒ 判据 C：触发点在连接器**上游**（本区段不可解释）")
    elif denom < GATE_MIN_DENOM:
        print("    ⇒ 样本不足：触发点无法从轨迹侧定位")
    elif far_hits[FAR_M] / denom >= GATE_SHARE:
        print("    ⇒ 判据 A：一步突降(far) 占多数 → 源码嫌疑表（遗留 0 / 初值 0 / 准入硬门）")
    else:
        print("    ⇒ 判据 B：非「突降(far)」占多数 → 回跟驰/队列口径，不再改 zipper 间距")
    return counts


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="连接器车停驶起点触发点探针（T-61A）",
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--label", default="sim")
    ap.add_argument("--net", default="runs/highM_decoded.xml")
    ap.add_argument("--pin", default=None, help="单点状态：vid,t")
    args = ap.parse_args(argv)
    road_len = road_lengths_from_net(args.net)
    if not road_len:
        print(f"[warn] 读不到路网 {args.net} ⇒ 用内置折线长表", file=sys.stderr)
        road_len = dict(ROAD_LEN)
    try:
        tracks, meta, dt = read_all(args.csv)
    except ValueError as exc:
        print(f"{args.label}: 表头不合格 —— {exc}", file=sys.stderr)
        return 3
    except OSError as exc:
        print(f"{args.label}: 读不到 {args.csv}（{exc}）", file=sys.stderr)
        return 1
    if not tracks:
        print(f"{args.label}: 轨迹为空")
        return 1
    orig = meta["orig"]
    clen = infer_conn_len(args.csv, orig, road_len, dt)
    print(f"=== {args.label} ({'ORIG' if orig else 'ours'}, dt={dt}) ===")
    print("  conn_len 自标定（from_edge,from_lane）: 中位数 / 样本 / 来源")
    for key in sorted(clen):
        med, n, src = clen[key]
        flag = "" if src == "data" else "  [warn] 回落 XML 属性值"
        print(f"    {key}: {med:.4f} m / n={n} / {src}{flag}")
    if args.pin:
        return print_pin(args.pin, tracks, orig, clen, road_len, args.csv)
    oc = onsets_of(tracks, "connector", road_len)
    ob = onsets_of(tracks, "merge_band", road_len)
    print(f"  停驶起点：连接器 {len(oc)} / 进口带 {len(ob)}")
    report_zone("connector", tracks, oc, "connector", orig, clen, road_len)
    report_zone("merge_band", tracks, ob, "merge_band", orig, clen, road_len)
    return 0


def print_pin(pin: str, tracks: dict[str, Track], orig: bool, clen: dict,
              road_len: dict[int, float], path: str) -> int:
    """单点状态复现：前 3 帧 + 停驶首帧 + 两个前车 + 一句可直接跑的命令。"""
    vid, _, ts = pin.partition(",")
    t = round(float(ts), 3)
    tr = tracks.get(vid)
    if tr is None:
        print(f"  [pin] 轨迹里没有车辆 {vid}", file=sys.stderr)
        return 1
    j = _index_at(tr, t, DT / 2.0)  # 容差 = 半步：原版 sim_time 有 ±1e-4 抖动
    if j is None:
        print(f"  [pin] 车辆 {vid} 在 t={t} 没有样本", file=sys.stderr)
        return 1
    print(f"  [pin] vehicle={vid} t={t}")
    for k in range(j - 3, j + 1):
        if k < 0:
            continue
        print(f"    t={tr.t[k]:8.2f} edge={tr.edge[k]} lane={tr.lane[k]} conn={tr.conn[k]} "
              f"from=({tr.fedge[k]},{tr.flane[k]}) pos={tr.p[k]:9.3f} speed={tr.speed[k]:7.3f}")
    speeds = window_speeds(tr, j, "connector" if tr.conn[j] else "merge_band", road_len)
    if speeds:
        print(f"    分类 = {classify(speeds)}   速度窗 = {['%.2f' % s for s in speeds]}")
    lead = leaders(tracks, vid, j, orig, clen, road_len)
    for name in ("own", "zip"):
        val, gap = lead[name]
        print(f"    {name:4s} 前车：" + ("无" if val is None else
              f"id={val[1]} D={val[0]:8.3f} speed={val[2]:6.3f} gap={gap:7.3f}"))
    print(f"    min_gap = {lead['min_gap']}")
    print(f"    复现：python tools/conn_stop_onset.py {path} --pin {vid},{t}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
