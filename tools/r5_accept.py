#!/usr/bin/env python
"""R5 验收 7 项（`traj_diag` 3700 s 产物）—— **双口径并列**（TD-140）。

用法：
    python tools/r5_accept.py runs/r5/base.csv:默认 runs/r5/g0.csv:g0

口径约定（TD-140，批次 67 落地）
------------------------------
两侧对**连接器样本**的 edge 归属相反（原版保留上游 `from_edge`，本实现记下游），
而区域/RSU 圈都按 edge 过滤 ⇒ 单一列口径会**系统性地奖励「停在进口带」**。
本工具因此对每份 CSV 同时算两套口径，并按指标选官方口径：

| 口径 | 指标 | 理由 |
|---|---|---|
| `geo`（几何分类） | `rsu_mean_halting` | 连接器内停驶必须两侧同口径才可比（TD-140 的核心） |
| `col`（CSV 列） | `lane_changes` | 几何分类会改写 lane 归属（实测 2178 → 3109），列口径才是真实换道次数 |
| `col` | `ramp_speed_ms` / `merge_speed_ms` | **目标带本身是列口径下的原版值定的**（几何口径下原版自己也只有 11.18 < 11.2）；改口径必须先重定带，见 TD-142 |
| 无关 | `stop_events` / `mean_vehicle_count` / `unique_vehicles` / `peak_vehicle_count` / `inject_edge1` | 不经 region 过滤 ⇒ 两套必然相同 |

每行输出形如 `0.131 ✗ [0.131|0.131]`：左侧是**官方口径**值与判定，方括号里是**列口径|几何口径**原始值。
`--geometry` 保留为**强制全几何**（历史对拍用）；不传时按上表分指标。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

from flow_compare import analyse_dual, load, set_force_geometry

INJECT_T0 = 300.0
INJECT_T1 = 3600.0

# 指标 -> (目标下界, 目标上界, 单位)；None 表示不设界
#
# **带的来源**：§2.1「目标带来自原版实测」。TD-142（2026-12-14 批次 68）把两条速度指标也切到
# **几何口径**后，带必须按**同一规则**重新锚定到原版在新口径下的值，否则带与口径不自洽
# （旧带 `merge 11.2–12.2` 在几何口径下连**原版自己**都只有 11.183 < 11.2 ⇒ 出带）。
#
# 重锚规则（机械、可复核）：**半宽/偏移沿用旧带，中心改成原版在官方口径下的值**；
# 只动「原版落在自己带外」的那项，其余保持原样（最小改动）。
TARGETS = {
    "rsu_mean_halting": (0.10, 0.13, ""),  # 原版 geo 0.110 ∈ [0.10,0.13] ⇒ 无需重锚
    "stop_events": (350, 500, ""),  # 口径无关（原版 493）
    "ramp_speed_ms": (9.0, None, "m/s"),  # 原版 geo 9.655 ≥ 9.0 ⇒ 无需重锚
    # 旧带 11.7±0.5 的中心 11.7 = round(原版**列口径** 11.713)；原版**几何** 11.183 ⇒ 中心 11.2（round）
    "merge_speed_ms": (10.7, 11.7, "m/s"),
    "mean_vehicle_count": (45.7, 51.7, "veh"),  # 口径无关（原版 48.653）
    "lane_changes": (2112.7, 2243.3, ""),  # 仍走列口径（几何会改写 lane 归属）
    "inject_edge1": (0.619, None, "veh/s"),  # 口径无关（原版 0.726）
}

ORDER = list(TARGETS)

# 官方口径（TD-140/142）：`geo` = 按坐标分类，`col` = 信 CSV 的 edge/lane 列。
# 切到 `geo` 的都是**按 region 的 edge 过滤**算出来的量；`lane_changes` 必须留 `col`，
# 因为几何分类会改写 lane 归属（实测 2178 → 3109）。
METRIC_COHORT = {
    "rsu_mean_halting": "geo",  # 连接器内停驶：两侧 edge 归属相反，列口径整块漏计
    "ramp_speed_ms": "geo",
    "merge_speed_ms": "geo",
}

#: 两套口径**必然相同**的指标（不经 region/edge 过滤）—— 不同即实现有 bug，工具会报 FAIL。
COHORT_INVARIANT = ("stop_events", "mean_vehicle_count", "unique_vehicles", "peak_vehicle_count")


def injection(rows, edge: int = 1) -> float:
    """按 300–3600 s 窗口统计输入路段的注入率（辆/s）。"""
    first: dict[str, float] = {}
    for (t, vid, _x, _y, _sp, _lane, e) in rows:
        if e != edge:
            continue
        if vid not in first or t < first[vid]:
            first[vid] = t
    n = sum(1 for t in first.values() if INJECT_T0 <= t <= INJECT_T1)
    return n / (INJECT_T1 - INJECT_T0)


def metrics(path: Path) -> dict:
    """一份轨迹 → `{"col": {...}, "geo": {...}}`（外加口径无关的 `inject_edge1`）。"""
    rows = load(str(path))
    both = analyse_dual(rows)
    for mode in ("col", "geo"):
        st = both[mode]
        if "error" in st:
            raise SystemExit(f"{path}: {st['error']}")
        st.pop("series", None)
    both["inject_edge1"] = round(injection(rows), 3)
    return both


def cohort_of(name: str, force_geo: bool) -> str:
    if force_geo:
        return "geo"
    return METRIC_COHORT.get(name, "col")


def pick(st: dict, name: str, mode: str) -> float | None:
    if name == "inject_edge1":
        return st.get("inject_edge1")
    return st[mode].get(name)


def verdict(name: str, value: float) -> str:
    lo, hi, _ = TARGETS[name]
    if lo is not None and value < lo:
        return "✗"
    if hi is not None and value > hi:
        return "✗"
    return "✓"


def bands_fingerprint() -> str:
    """目标带 + 官方口径分配的**内容指纹**（供 `gate.py` 防「把带放宽」）。

    TD-148-③（批次 77）：`band_selfcheck.py` 只防「原版自己出带」，不防有人为了让我们通过而
    **单侧放宽带** —— 那会让原版仍然进带、门禁仍绿。指纹把「带 + 口径分配」变成一份可比的字面量：
    合法重锚（如 TD-142）必须同时更新 `gate.py::BANDS_FINGERPRINT`，否则 `gate --full` 判 FAIL。

    口径与顺序固定（`ORDER`），值用 JSON 的确定性文本：只改注释/叙述不影响指纹；
    改任何边界值/单位/口径归属都会变。
    """
    payload = json.dumps(
        {
            "targets": [[k, TARGETS[k][0], TARGETS[k][1], TARGETS[k][2]] for k in ORDER],
            "cohort": [[k, METRIC_COHORT.get(k, "col")] for k in ORDER],
        },
        ensure_ascii=False,
        separators=(",", ":"),
    )
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csvs", nargs="+", help="path 或 path:label")
    ap.add_argument("--geometry", action="store_true",
                    help="强制全部指标走几何口径（历史对拍用；默认按指标分口径，见文件头表）")
    args = ap.parse_args(argv)
    set_force_geometry(False)  # 分口径由 cohort_of 决定，全局开关不再生效

    cols: list[tuple[str, dict]] = []
    for item in args.csvs:
        if ":" in item and not Path(item).exists():
            raw, label = item.rsplit(":", 1)
        else:
            raw, label = item, Path(item).stem
        cols.append((label, metrics(Path(raw))))

    # 自检：口径无关的量两套必须相同（不同 ⇒ 我们的分类污染到了无关指标）
    bad: list[str] = []
    for lab, st in cols:
        for name in COHORT_INVARIANT:
            a, b = st["col"].get(name), st["geo"].get(name)
            if a is not None and b is not None and a != b:
                bad.append(f"{lab}.{name}: col={a} geo={b}")

    head = f"{'metric':20s} {'target':>16s} {'coh':>4s} " + " ".join(f"{lab:>22s}" for lab, _ in cols)
    print(head)
    print("-" * len(head))
    for name in ORDER:
        lo, hi, unit = TARGETS[name]
        if lo is not None and hi is not None:
            tgt = f"{lo:g}–{hi:g}{unit}"
        elif lo is not None:
            tgt = f">={lo:g}{unit}"
        else:
            tgt = f"<={hi:g}{unit}"
        cells = []
        for _lab, st in cols:
            mode = cohort_of(name, args.geometry)
            v = pick(st, name, mode)
            if v is None:
                cells.append(f"{'-':>22s}")
                continue
            raw_col, raw_geo = pick(st, name, "col"), pick(st, name, "geo")
            both = f"[{raw_col:g}|{raw_geo:g}]" if raw_col is not None and raw_geo is not None else ""
            cells.append(f"{f'{v:g} {verdict(name, v)} {both}':>22s}")
        print(f"{name:20s} {tgt:>16s} {('geo' if args.geometry else METRIC_COHORT.get(name, 'col')):>4s} "
              + " ".join(cells))

    for name in ("rsu_mean_speed_ms", "vsl_speed_ms", "trip_time_mean_s",
                 "rsu_mean_vehicle_count", "merge_mean_vehicle_count", "ramp_mean_vehicle_count"):
        cells = []
        for _lab, st in cols:
            a, b = pick(st, name, "col"), pick(st, name, "geo")
            cells.append(f"{f'{a:g}|{b:g}':>22s}" if a is not None and b is not None else f"{'-':>22s}")
        print(f"{name:20s} {'(诊断 col|geo)':>16s} {'-':>4s} " + " ".join(cells))

    if bad:
        print("\n[口径自检 FAIL] 以下口径无关指标两套不一致（实现 bug，不是数据差异）：")
        for line in bad:
            print(f"  - {line}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
