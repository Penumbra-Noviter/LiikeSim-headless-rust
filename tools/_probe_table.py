#!/usr/bin/env python
"""_probe_table.py —— 只读诊断探针共用的表格 / 行解析 / 格式化 helper（TD-212 / T-137A）。

为什么需要这个模块（TD-212，架构审查 2026-12-19 候选 #2，弱强度）
----------------------------------------------------------------------------------------
`edge_speed_probe.py` / `merge_capacity_probe.py` / `ramp_capacity_probe.py` 三个只读探针
各自复制了 `_fmt` / `_pct` / `_q` / `_share` / `_split_row` / `_split_arg` / `_header`
（同名同体，逐字对照）。探针读的是同一份 CSV 行与同一种 `path:label` 命令行约定，
一份口径三处维护 ⇒ 抽到这里统一。

边界（T-137A 明确**不**抽什么）
-------------------------------
**只收同名同体**的 helper。形状不同的一律不并：
- `zip_sustain_probe._pct(hit, total)`（整数计数口径）与 `merge/ramp._pct(v)`（比例口径）
  同名不同义；`zip_sustain_probe._split_arg` 无 `os.path.exists` 优先且用 `LABEL_SUFFIX_CHARS`
  —— 两者保持本地实现，不套用本模块。
- `dwell_decomp._pct(hist, q)`（直方图分位）与 `_fmt_pct`（定宽 `5.2f%`）、`_split_item`
  （返回 `(path, stem)`）语义不同，保持本地。
- 各探针的 `analyse` / `gate*` / `report` 是各探针自己的统计口径，一概不动。

自检::

    python tools/_probe_table.py      # 0 = 通过；1 = 语义漂移
"""

from __future__ import annotations

import os
import sys
import tempfile
from pathlib import Path

__all__ = [
    "fmt_num",
    "fmt_pct_ratio",
    "quantile_nearest",
    "ratio_or_none",
    "read_csv_header",
    "split_path_label",
    "split_probe_row",
]


def fmt_num(v: float | None, digits: int = 2, unit: str = "") -> str:
    """数值格式化；`None` 打成 `n/a`（`unit` 直接拼在数字后）。"""
    return "n/a" if v is None else f"{v:.{digits}f}{unit}"


def fmt_pct_ratio(v: float | None, digits: int = 1) -> str:
    """比例（0.123）格式化成百分比文本（`12.3%`）；`None` 打成 `n/a`。"""
    return "n/a" if v is None else f"{100.0 * v:.{digits}f}%"


def quantile_nearest(vals: list[float], q: float) -> float | None:
    """最近秩分位（`q ∈ [0,1]`）；空列表返回 `None`（不伪造 0）。"""
    if not vals:
        return None
    s = sorted(vals)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def ratio_or_none(a: int, b: int) -> float | None:
    """`a/b`；分母为 0 返回 `None`。"""
    return a / b if b else None


def split_path_label(arg: str) -> tuple[str, str]:
    """把 `path:label` 拆开；整串是存在的路径时优先（评审 S6：`D:\\tmp` 不得被截成 `D`）。"""
    if os.path.exists(arg):
        return arg, ""
    path, sep, label = arg.rpartition(":")
    if sep and path and label and not label.lower().endswith((".csv", ".txt")):
        return path, label
    return arg, ""


def read_csv_header(path: str) -> list[str]:
    """读 CSV 首行表头（缺列检查用；空文件返回空列表）。"""
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        return [c.strip() for c in fh.readline().split(",") if c.strip()]


def split_probe_row(r: tuple, orig_layout: bool) -> tuple:
    """把一行拆成 `(t, vid, speed, lane, edge, raw_pos, is_conn)`。

    `is_conn`：原版看 `is_transfer`，本实现看 `pos < 0`（`CODE_WIKI.md` §8.3）。
    `raw_pos` 在连接器行上语义两侧不同：原版是**进度**（需 `conn_len` 换算成负里程），
    本实现已经是负里程 —— 由调用方按 `orig_layout` 处理。
    """
    t, vid, _x, _y, sp, lane, edge, pos, position, tr = r
    is_conn = (tr == 1.0) if tr is not None else (pos is not None and pos < 0.0)
    raw = (position if position is not None else 0.0) if orig_layout else \
          (pos if pos is not None else 0.0)
    return t, vid, sp, int(lane), int(edge), raw, is_conn


def _self_check() -> int:
    """自检（纯函数 + 临时文件，不依赖语料）：格式 / 分位 / 比例 / 路径标签 / 行解析 / 表头。"""
    problems: list[str] = []
    if fmt_num(None) != "n/a" or fmt_num(1.234, 2) != "1.23" or fmt_num(2.0, 1, " m") != "2.0 m":
        problems.append("fmt_num 语义不符")
    if fmt_pct_ratio(None) != "n/a" or fmt_pct_ratio(0.1234, 1) != "12.3%" \
            or fmt_pct_ratio(0.5, 2) != "50.00%":
        problems.append("fmt_pct_ratio 语义不符")
    if quantile_nearest([], 0.5) is not None or quantile_nearest([3.0, 1.0, 2.0], 0.5) != 2.0 \
            or quantile_nearest([5.0], 0.9) != 5.0:
        problems.append("quantile_nearest 语义不符")
    if ratio_or_none(3, 4) != 0.75 or ratio_or_none(1, 0) is not None:
        problems.append("ratio_or_none 语义不符")
    if split_path_label("/a/b.csv:lbl") != ("/a/b.csv", "lbl") \
            or split_path_label("/a/b.csv:lbl.csv") != ("/a/b.csv:lbl.csv", "") \
            or split_path_label("/no/such/path") != ("/no/such/path", ""):
        problems.append("split_path_label 语义不符")
    r = (7.5, "v1", 0.0, 0.0, 12.0, 2.0, 5.0, -3.0, 9.0, None)
    got_ours = split_probe_row(r, False)
    got_orig = split_probe_row((7.5, "v1", 0.0, 0.0, 12.0, 2.0, 5.0, -3.0, 9.0, 1.0), True)
    if got_ours != (7.5, "v1", 12.0, 2, 5, -3.0, True):
        problems.append(f"split_probe_row 本实现口径不符：{got_ours!r}")
    if got_orig != (7.5, "v1", 12.0, 2, 5, 9.0, True):
        problems.append(f"split_probe_row 原版口径不符：{got_orig!r}")
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "h.csv"
        p.write_text(" t , vid ,speed\n1,2,3\n", encoding="utf-8")
        if read_csv_header(str(p)) != ["t", "vid", "speed"]:
            problems.append(f"read_csv_header 不符：{read_csv_header(str(p))!r}")

    if problems:
        for pr in problems:
            print(f"[FAIL] {pr}", file=sys.stderr)
        return 1
    print("[OK] _probe_table 自检通过（格式 / 分位 / 比例 / 路径标签 / 行解析 / 表头）")
    return 0


if __name__ == "__main__":
    sys.exit(_self_check())