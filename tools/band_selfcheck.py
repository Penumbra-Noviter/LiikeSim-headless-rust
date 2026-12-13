#!/usr/bin/env python
"""目标带**自洽性**门禁：原版轨迹在 `r5_accept` 的官方口径下必须**每一项都进带**。

存在理由（TD-142，2026-12-14 批次 68）
------------------------------------
`PROJECT_REFERENCE.md` §2.1 的带「来自原版实测」。一旦某指标的**官方口径**变了，带不跟着重锚，
就会出现「原版自己都判 ✗」的自相矛盾（实测发生过：`merge` 旧带 11.2–12.2，原版几何口径 11.183）。
本脚本把这条**变成可执行判据**：每次改带/改口径都跑一遍，红即说明带与口径不自洽。

用法
----
    python tools/band_selfcheck.py                 # 默认读 runs/orig_sock_highM/traj.csv
    python tools/band_selfcheck.py --orig <csv>

退出码：`0` 全部进带 / `1` 有指标出带（打印是哪几项，并给出「原版值 vs 带」）/
`3` 读不到原版轨迹（基准文件被删/路径错）。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import r5_accept as ra

DEFAULT_ORIG = "runs/orig_sock_highM/traj.csv"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--orig", default=DEFAULT_ORIG, help=f"原版轨迹 CSV（默认 {DEFAULT_ORIG}）")
    args = ap.parse_args(argv)

    path = Path(args.orig)
    if not path.exists():
        print(f"读不到原版轨迹：{path}（基准文件不应被删除，见 AGENTS.md §6「基准数据」）", file=sys.stderr)
        return 3

    st = ra.metrics(path)
    out: list[str] = []
    for name in ra.ORDER:
        mode = ra.cohort_of(name, False)
        v = ra.pick(st, name, mode)
        if v is None:
            out.append(f"{name:20s} 缺值（{mode}）")
            continue
        lo, hi, unit = ra.TARGETS[name]
        ok = ra.verdict(name, v) == "✓"
        band = f"{lo:g}–{hi:g}{unit}" if lo is not None and hi is not None else (
            f">={lo:g}{unit}" if lo is not None else f"<={hi:g}{unit}")
        out.append(f"[{'OK' if ok else 'FAIL'}] {name:20s} {mode}  原版 = {v:g}  带 = {band}")
    bad = [ln for ln in out if ln.startswith("[FAIL]")]

    print(f"原版轨迹：{path}")
    for ln in out:
        print("  " + ln)
    if bad:
        print(f"\n带与口径不自洽：{len(bad)} 项 —— 按 TD-142 的规则重锚（半宽/偏移不变，中心改成原版新口径值），"
              "不要为了让我们的配置通过而放宽带。")
        return 1
    print("\n全部进带：带的定义与官方口径自洽。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
