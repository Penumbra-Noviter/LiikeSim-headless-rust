#!/usr/bin/env python
"""m1_parity_diff.py —— 原版黄金响应 vs 本实现的**逐字段 diff**（T-110 硬验收）。

工作原理
--------
`tools/orig_cmd_probe.py` 把「23 条命令 + 各自立刻回读」写成一棵**可复跑的脚本**，并把每侧的观测
压成一组跨实现可比量（`checks`：`text` 逐字 / `num` 容差 / `int` / `json` / `set` / `bool` /
`num_rel`）。本工具用**同一份脚本**在本实现侧再跑一遍（真 socket，端口默认 7034），然后按
`(命令, check_id)` 配对逐条比较：

| 分类 | 含义 | 是否失败 |
|---|---|---|
| `一致` | 两侧取值（逐字/整数/集合/布尔）完全相等 | 否 |
| `数值差异（容差内）` | 浮点差在容差内（默认 `1e-3`；A6 的横向吸附另有 1.75 m 口径） | 否 |
| `不一致` | 超出容差 / 文本不同 / 结构不同 | **是（退出码 1）** |
| `预期不一致` | 已记已知差异（原版缺陷或有意偏差），差异已登记进报告 | 否（但逐条列出） |
| `参考（动态量）` | 轨迹相关的动态量（speed/position/x/y…），数值不同属正常，仅记录 | 否 |
| `原版未确认` | 原版侧无该观测（场景被换道 NPE 重置 / 角色缺货） | 否（列入未覆盖） |
| `本实现未实现` | 本实现侧缺该观测或返回未实现 | 否（列入未覆盖） |

用法：
    python tools/m1_parity_diff.py                       # 起本实现(7034) → 采集 → diff → 退出码
    python tools/m1_parity_diff.py --ours-dir runs/ours_cmds   # 用已采集的本实现数据
    python tools/m1_parity_diff.py --attach-ours --ours-port 7034

`--orig` 的默认值**不是**本文件里的字面量，而是 `orig_cmd_probe.DEFAULT_OUT`——它指向受版本控制的
M1 黄金语料目录（`tools/golden/` 下，环境重建后仍可复跑）。显式 `--orig <目录>` 会覆盖它，
保留指向任意外部语料的能力（回退路径）。

退出码：0 = 无不一致；1 = 存在不一致；3 = 环境不可用（任一侧起不来）。
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Any, Sequence

from _spawn import no_window
from orig_cmd_probe import (
    DEFAULT_NET,
    DEFAULT_OUT,
    DEFAULT_WARMUP,
    START_PARAMS,
    SceneUnavailable,
    SocketSim,
    run_script,
    stop_proc,
    write_docs,
)

__all__ = [
    "CAT_CONSISTENT",
    "CAT_TOLERANCE",
    "CAT_MISMATCH",
    "CAT_EXPECTED",
    "CAT_SOFT",
    "CAT_ORIG_UNKNOWN",
    "CAT_OURS_MISSING",
    "DEFAULT_OURS_PORT",
    "DEFAULT_OURS_EXE",
    "Row",
    "compare_docs",
    "collect_ours",
    "main",
]

DEFAULT_OURS_PORT = 7034
DEFAULT_OURS_EXE = os.path.join("target", "release", "liikesim-rs.exe")
DEFAULT_OURS_OUT = os.path.join("runs", "ours_cmds")
DEFAULT_LOG = os.path.join("runs", "m1_parity_diff.log")
DEFAULT_TOL = 1e-3

CAT_CONSISTENT = "一致"
CAT_TOLERANCE = "数值差异（容差内）"
CAT_MISMATCH = "不一致"
CAT_EXPECTED = "预期不一致"
CAT_SOFT = "参考（动态量）"
CAT_ORIG_UNKNOWN = "原版未确认"
CAT_OURS_MISSING = "本实现未实现"

FAIL_CATEGORIES = (CAT_MISMATCH,)

#: **预期不一致白名单**（check_id 后缀 → 理由）。用后缀匹配以覆盖多命令同形项。
#: 只放「已登记进 PROJECT_REFERENCE §4 / TECH_DEBT 的已知差异」，**不允许**把未定论的
#: 差异塞进来当门禁放行——新增条目必须同时有文档登记。
EXPECTED_DIFF_OVERRIDES: dict[str, str] = {
    "first_step_speed": "TD-16 注入车前 4 步不加速（原版保持 normSpeed，本实现第 1 步即加速）；机理未明，已裁决不修",
    "first_step_pos_delta": "TD-16 的位移同源项（第 1 步位移 1.667 vs 1.737）",
}


def _is_expected_diff(command: str, check_id: str) -> bool:
    """`EXPECTED_DIFF_OVERRIDES` 的后缀匹配（`check_id` 形如 `first_step_speed`）。"""
    return any(check_id.endswith(key) for key in EXPECTED_DIFF_OVERRIDES)


@dataclass
class Row:
    """一条 diff 结果：同一个 `check_id` 在两侧的取值与判定。"""

    command: str
    check_id: str
    kind: str
    orig: Any
    ours: Any
    category: str
    note: str = ""

    @property
    def key(self) -> str:
        """`<命令>.<check_id>`，与 `_meta.assumptions` 里的引用口径一致。"""
        return f"{self.command}.{self.check_id}"


# --------------------------------------------------------------------------- 比较原语
def _as_float(value: Any) -> float | None:
    """尽力把值转成 float（None/布尔/不可解析 → None）。"""
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return float(str(value))
    except ValueError:
        return None


def _json_equal(a: Any, b: Any, tol: float) -> bool:
    """结构相等，浮点按 `tol` 比较（用于 `json` 类检查）。"""
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_json_equal(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_json_equal(a[k], b[k], tol) for k in a)
    fa, fb = _as_float(a), _as_float(b)
    if fa is not None and fb is not None:
        return fa == fb or abs(fa - fb) <= tol
    return a == b


def _compare_one(kind: str, orig: Any, ours: Any, tol: float) -> tuple[bool, bool]:
    """返回 `(是否相等, 是否在容差内但不相等)`。"""
    if kind in ("num", "num_rel"):
        fo, fu = _as_float(orig), _as_float(ours)
        if fo is None or fu is None:
            return fo is None and fu is None, False
        if fo == fu:
            return True, False
        delta = abs(fo - fu)
        if kind == "num_rel":
            scale = max(abs(fo), 1e-9)
            return False, delta / scale <= tol
        return False, delta <= tol
    if kind == "int":
        io_, iu = _as_float(orig), _as_float(ours)
        if io_ is None or iu is None:
            return io_ is None and iu is None, False
        return io_ == iu, False
    if kind == "set":
        return sorted(map(str, orig or [])) == sorted(map(str, ours or [])), False
    if kind == "json":
        return _json_equal(orig, ours, tol), False
    if kind == "bool":
        return bool(orig) == bool(ours), False
    # 默认按文本逐字
    return str(orig).strip() == str(ours).strip(), False


# --------------------------------------------------------------------------- 主比较
def compare_docs(
    orig_docs: dict[str, dict[str, Any]],
    ours_docs: dict[str, dict[str, Any]],
    tol: float = DEFAULT_TOL,
) -> list[Row]:
    """把两侧的 `{命令: 文档}` 按 `(命令, check_id)` 配对比较，返回全部 diff 行。"""
    rows: list[Row] = []
    commands = sorted(set(k for k in orig_docs if k != "_meta") | set(k for k in ours_docs if k != "_meta"))
    for command in commands:
        o_doc = orig_docs.get(command, {}) or {}
        u_doc = ours_docs.get(command, {}) or {}
        o_checks = o_doc.get("checks", {}) or {}
        u_checks = u_doc.get("checks", {}) or {}
        for check_id in sorted(set(o_checks) | set(u_checks)):
            o = o_checks.get(check_id)
            u = u_checks.get(check_id)
            if o is None:
                rows.append(Row(command, check_id, (u or {}).get("kind", "?"), None,
                                (u or {}).get("value"), CAT_ORIG_UNKNOWN,
                                "原版侧无该观测（场景重置/角色缺货）"))
                continue
            kind = o.get("kind", "text")
            note = o.get("note", "") or ""
            if u is None:
                rows.append(Row(command, check_id, kind, o.get("value"), None,
                                CAT_OURS_MISSING, note))
                continue
            if kind == "skip" or u.get("kind") == "skip":
                rows.append(Row(command, check_id, "skip", o.get("value"), u.get("value"),
                                CAT_ORIG_UNKNOWN, o.get("note") or u.get("note") or "该观测未取得"))
                continue
            eff_tol = o.get("tol")
            eff_tol = tol if eff_tol is None else float(eff_tol)
            equal, in_tol = _compare_one(kind, o.get("value"), u.get("value"), eff_tol)
            if equal:
                category = CAT_CONSISTENT
            elif in_tol:
                category = CAT_TOLERANCE
            elif o.get("expected_diff") or _is_expected_diff(command, check_id):
                category = CAT_EXPECTED
            elif o.get("soft"):
                category = CAT_SOFT
            else:
                category = CAT_MISMATCH
            rows.append(Row(command, check_id, kind, o.get("value"), u.get("value"), category, note))
    return rows


# --------------------------------------------------------------------------- 本实现侧采集
def _launch_ours(exe: str, net: str, port: int, log_path: str, timeout: float = 90.0) -> tuple[subprocess.Popen[bytes], SocketSim]:
    """起本实现 `serve` 并等端口就绪。"""
    if not os.path.exists(exe):
        raise SceneUnavailable(f"本实现可执行文件不存在：{exe}（先 cargo build --release）")
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    fh = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen([exe, "serve", "--net", net, "--dt", "0.1", "--port", str(port)],
                            stdout=fh, stderr=subprocess.STDOUT, **no_window())
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            return proc, SocketSim(port=port, timeout=30.0)
        except OSError:
            if proc.poll() is not None:
                raise SceneUnavailable(f"本实现已退出（exit={proc.returncode}），日志见 {log_path}")
            time.sleep(0.3)
    proc.terminate()
    raise SceneUnavailable(f"本实现端口 {port} 在 {timeout:.0f}s 内未就绪，日志见 {log_path}")


def collect_ours(
    net: str,
    exe: str,
    port: int,
    out_dir: str,
    warmup: int = DEFAULT_WARMUP,
    attach: bool = False,
    log: Any = print,
) -> dict[str, dict[str, Any]]:
    """在本实现侧执行同一份脚本并落盘，返回 `{命令: 文档}`。"""
    start_params = dict(START_PARAMS)
    start_params["roadNetworkXmlFilePath"] = net
    proc: subprocess.Popen[bytes] | None = None
    sim: SocketSim | None = None
    try:
        if attach:
            sim = SocketSim(port=port, timeout=30.0)
            log(f"[ours] 已连上 127.0.0.1:{port}（attach）")
        else:
            proc, sim = _launch_ours(exe, net, port, os.path.join(out_dir, "serve.log"))
            log(f"[ours] 本实现已就绪 127.0.0.1:{port}（pid={proc.pid}）")
        docs = run_script("ours", sim, start_params, warmup=warmup, log=log)
        write_docs(out_dir, docs)
        return docs
    finally:
        if sim is not None:
            try:
                sim.close()
            except OSError as exc:
                log(f"    [warn] 关闭连接失败（不影响已落盘结果）：{exc!r}")
        stop_proc(proc)


def _load_docs(directory: str) -> dict[str, dict[str, Any]]:
    """从目录读回 `{命令: 文档}`（`_meta.json` 一并读入）。"""
    if not os.path.isdir(directory):
        raise SceneUnavailable(f"目录不存在：{directory}")
    docs: dict[str, dict[str, Any]] = {}
    for name in sorted(os.listdir(directory)):
        if not name.endswith(".json"):
            continue
        path = os.path.join(directory, name)
        with open(path, encoding="utf-8") as fh:
            docs[name[:-5]] = json.load(fh)
    return docs


# --------------------------------------------------------------------------- 报告
CATEGORY_ORDER = (
    CAT_CONSISTENT, CAT_TOLERANCE, CAT_MISMATCH, CAT_EXPECTED, CAT_SOFT,
    CAT_ORIG_UNKNOWN, CAT_OURS_MISSING,
)


def _fmt(value: Any) -> str:
    """把检查值压成单行文本（诊断用）。"""
    text = json.dumps(value, ensure_ascii=False) if not isinstance(value, str) else value
    return text if len(text) <= 90 else text[:87] + "..."


def _assumption_lines(rows: Sequence[Row], assumptions: dict[str, list[str]]) -> list[str]:
    """按 `_meta.assumptions` 把 6 条假设折算成「事实 / 被推翻 / 未覆盖」结论。"""
    by_key = {row.key: row for row in rows}
    lines: list[str] = []
    for name in sorted(assumptions):
        cats: list[str] = []
        detail: list[str] = []
        for ref in assumptions[name]:
            row = by_key.get(ref)
            if row is None:
                cats.append(CAT_ORIG_UNKNOWN)
                detail.append(f"{ref}=缺失")
                continue
            cats.append(row.category)
            detail.append(f"{ref}={row.category}")
        if any(c in FAIL_CATEGORIES for c in cats):
            verdict = "被推翻（存在不一致）"
        elif any(c in (CAT_ORIG_UNKNOWN, CAT_OURS_MISSING, CAT_SOFT) for c in cats):
            verdict = "未覆盖（部分观测未取得或仅参考）"
        else:
            verdict = "事实（与实测一致）"
        lines.append(f"  {name}: {verdict}")
        lines.append(f"      " + "；".join(detail))
    return lines


def _summary(rows: Sequence[Row]) -> dict[str, int]:
    """按分类统计条数。"""
    out = {cat: 0 for cat in CATEGORY_ORDER}
    for row in rows:
        out[row.category] = out.get(row.category, 0) + 1
    return out


def _render(rows: Sequence[Row], assumptions: dict[str, list[str]], vendored: tuple[str, str]) -> str:
    """生成完整报告文本（stdout 摘要 + 落盘日志共用同一份内容）。"""
    counts = _summary(rows)
    out: list[str] = []
    out.append("=" * 78)
    out.append("M1 原版在线对拍（T-110）：逐字段 diff")
    out.append("=" * 78)
    out.append(f"原版黄金响应：{vendored[0]}")
    out.append(f"本实现响应：  {vendored[1]}")
    out.append(f"浮点容差：{DEFAULT_TOL}（A6 的横向吸附单列 1.75 m 口径；A8 统计均值用相对 5%）")
    out.append("")
    out.append("【6 条假设结论】")
    out.extend(_assumption_lines(rows, assumptions))
    out.append("")
    out.append("【按命令统计】")
    for command in sorted({row.command for row in rows}):
        sub = [row for row in rows if row.command == command]
        c = _summary(sub)
        out.append(
            f"  {command:<40} 一致={c[CAT_CONSISTENT]:<3} 容差内={c[CAT_TOLERANCE]:<2}"
            f" 不一致={c[CAT_MISMATCH]:<2} 预期不一致={c[CAT_EXPECTED]:<2}"
            f" 参考={c[CAT_SOFT]:<2} 原版未确认={c[CAT_ORIG_UNKNOWN]:<2}"
            f" 本实现未实现={c[CAT_OURS_MISSING]:<2}"
        )
    out.append("")
    out.append("【非「一致」明细】")
    loud = [row for row in rows if row.category != CAT_CONSISTENT]
    if not loud:
        out.append("  （无：所有检查项逐值相等）")
    for row in loud:
        out.append(f"  [{row.category}] {row.key} ({row.kind})")
        out.append(f"      原版={_fmt(row.orig)}  本实现={_fmt(row.ours)}")
        if row.note:
            out.append(f"      备注：{row.note}")
    out.append("")
    out.append("【总计】")
    for cat in CATEGORY_ORDER:
        out.append(f"  {cat}: {counts[cat]}")
    out.append(f"  检查项合计: {len(rows)}")
    out.append(f"  退出码判定：{'失败（存在不一致）' if counts[CAT_MISMATCH] else '通过（无不一致）'}")
    return "\n".join(out) + "\n"


# --------------------------------------------------------------------------- CLI
def main(argv: list[str] | None = None) -> int:
    """CLI 入口：采集本实现侧 → 逐字段 diff → 打印/落盘 → 退出码。"""
    ap = argparse.ArgumentParser(description="原版黄金响应 vs 本实现的逐字段 diff")
    ap.add_argument("--orig", default=DEFAULT_OUT, help="原版黄金响应目录")
    ap.add_argument("--ours-dir", default="", help="已采集的本实现响应目录（给了就不再起服务）")
    ap.add_argument("--ours-out", default=DEFAULT_OURS_OUT, help="本实现响应输出目录")
    ap.add_argument("--ours-port", type=int, default=DEFAULT_OURS_PORT, help="本实现端口（默认 7034）")
    ap.add_argument("--ours-exe", default=DEFAULT_OURS_EXE, help="本实现可执行文件")
    ap.add_argument("--net", default=DEFAULT_NET, help="路网 XML（两侧同一份）")
    ap.add_argument("--warmup", type=int, default=DEFAULT_WARMUP, help="每个 phase 的 warm-up 步数")
    ap.add_argument("--attach-ours", action="store_true", help="连一个已在跑的本实现（不负责起停）")
    ap.add_argument("--log", default=DEFAULT_LOG, help="diff 报告输出路径")
    args = ap.parse_args(argv)

    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    lines: list[str] = []

    def log(msg: str = "") -> None:
        print(msg, flush=True)
        lines.append(msg)

    try:
        orig_docs = _load_docs(args.orig)
    except SceneUnavailable as exc:
        print(f"!! 原版黄金响应不可用：{exc}（先跑 python tools/orig_cmd_probe.py）")
        return 3
    if not orig_docs:
        print(f"!! 原版黄金响应为空：{args.orig}")
        return 3

    if args.ours_dir:
        try:
            ours_docs = _load_docs(args.ours_dir)
        except SceneUnavailable as exc:
            print(f"!! 本实现响应不可用：{exc}")
            return 3
        ours_src = args.ours_dir
    else:
        try:
            ours_docs = collect_ours(
                args.net, args.ours_exe, args.ours_port, args.ours_out,
                warmup=args.warmup, attach=args.attach_ours, log=log,
            )
        except (SceneUnavailable, OSError) as exc:
            print(f"!! 本实现不可用：{exc}")
            return 3
        ours_src = args.ours_out

    rows = compare_docs(orig_docs, ours_docs)
    assumptions = (orig_docs.get("_meta", {}) or {}).get("assumptions", {})
    report = _render(rows, assumptions, (args.orig, ours_src))
    print(report, end="")
    with open(args.log, "w", encoding="utf-8") as fh:
        fh.write(report)
        fh.write("\n运行日志：\n")
        fh.write("\n".join(lines) + "\n")
    counts = _summary(rows)
    return 1 if counts[CAT_MISMATCH] else 0


if __name__ == "__main__":
    sys.exit(main())
