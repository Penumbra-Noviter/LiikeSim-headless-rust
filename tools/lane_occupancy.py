"""临时分析脚本：统一「连接器样本」口径，重新算各车道占用/速度。

问题：原版轨迹把连接器上的车标成 `is_transfer=1`，且 `edge` 记作**下游路段**、
`position` 是连接器相对里程 (0–40 m)；本实现把同样的车记成 `pos < 0`。
README 6.3 的对照表里 ORIG 列用了「不过滤」、BASE 列用了「过滤」——
ORIG 的 transfer 样本占 10.3%，这个口径差足以伪造「原版更爱用最左车道」的结论。

本工具给出三种口径：
  A) 全部样本           —— ORIG 含 transfer / BASE 含 pos<0
  B) 只算路段内样本      —— 两侧都剔除连接器样本（严格同口径）
  C) 时间窗 300–3600 s  —— 与验收窗口一致
"""
from __future__ import annotations

import sys
from collections import defaultdict


def load(path: str, is_rust: bool, mode: str) -> tuple[dict, int, set, int]:
    occ: dict[tuple[int, int], int] = defaultdict(int)
    spd: dict[tuple[int, int], float] = defaultdict(float)
    steps: set[float] = set()
    conn_n = 0
    total = 0
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        header = f.readline().strip().split(",")
        c = {n: i for i, n in enumerate(header)}
        ti = c.get("is_transfer")
        pc = c.get("pos", c.get("position"))
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < len(header):
                continue
            try:
                t = float(p[c["sim_time"]])
                e = int(float(p[c["edge"]]))
                l = int(float(p[c["lane"]]))
                sp = float(p[c["speed"]])
                pos = float(p[pc])
            except (ValueError, KeyError):
                continue
            total += 1
            in_conn = (int(float(p[ti])) == 1) if ti is not None else (pos < 0)
            if in_conn:
                conn_n += 1
            if mode in ("B", "C") and in_conn:
                continue
            if mode == "C" and not (300.0 <= t <= 3600.0):
                continue
            occ[(e, l)] += 1
            spd[(e, l)] += sp
            steps.add(round(t, 1))
    return {"occ": occ, "spd": spd, "steps": len(steps)}, conn_n, steps, total


def main() -> int:
    specs = []
    for a in sys.argv[1:]:
        if ":" in a and not a[1:3] == ":\\":
            p, lab = a.rsplit(":", 1)
            specs.append((p, lab, False))
        else:
            specs.append((a, a, False))

    keys = [(2, 1), (2, 2), (2, 3), (3, 1), (3, 2), (3, 3), (4, 1), (4, 2), (5, 1)]
    for mode in ("A", "B", "C"):
        print(f"########## 口径 {mode} ##########")
        print(f"  {'车道':>12}" + "".join(f"{lab:>22}" for _p, lab, _r in specs))
        res = []
        for path, lab, _r in specs:
            d, conn_n, _steps, total = load(path, False, mode)
            res.append(d)
            print(f"  # {lab}: 连接器样本 {conn_n}/{total} = {conn_n/max(total,1):.2%}"
                  f"  （该口径下剔除后参与统计 {sum(d['occ'].values())} 样本）")
        for k in keys:
            cells = []
            for d in res:
                n = d["occ"].get(k, 0)
                if not n:
                    cells.append(f"{'-':>22}")
                    continue
                cells.append(f"{n/d['steps']:8.2f}辆 @{d['spd'][k]/n:6.2f}")
            print(f"  edge{k[0]} lane{k[1]}" + "".join(cells))
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
