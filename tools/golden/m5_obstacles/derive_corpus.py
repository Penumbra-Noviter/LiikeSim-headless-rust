#!/usr/bin/env python
"""derive_corpus.py —— 从原版实测响应**机械派生** m5 对拍语料。

输入：`tools/golden/m5_obstacles/orig_responses.json`（`tools/m5_probe.py` 的采集产物，
全部 `raw` 为原版 jar 在线实测）。
输出：`tools/golden/m5_obstacles/m5_obstacles.json`（喂给 `tools/m2_parity_diff.py`）。

## 为什么要有这个脚本（而不是手写语料）

语料的 `expected` 必须**逐字来自原版实测**，不能是手打的。本脚本只做三件事：
① 挑哪些实测 case 进语料（`PLAN` 表：id / mode / covers / setup，**不含任何响应字面量**）；
② 把 `orig_responses.json` 里对应 case 的 `raw` 原样搬进 `expected`（该解析成 JSON 的按
   `mode` 解析；`D3` 类保持 `None`，因为原版对这些输入**关连接、无串可抄**）；
③ 拼出 `meta` 自述块。

⇒ 脚本里**一个响应字面量都没有**：改原版响应后必须重跑 `--write` 语料才会变，
这就是「语料 ≠ 手工编造」的机器证明。

## 用法

    python tools/golden/m5_obstacles/derive_corpus.py --check    # 语料与实测不一致 ⇒ exit 1
    python tools/golden/m5_obstacles/derive_corpus.py --write    # 重新生成语料
    python tools/golden/m5_obstacles/derive_corpus.py --print    # 打印将生成的语料到 stdout

退出码：0 一致 / 1 有漂移（`--check`）或写失败。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any

__all__ = ["PLAN", "META", "build_corpus", "main"]

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "orig_responses.json")
_OUT = os.path.join(_HERE, "m5_obstacles.json")

EXIT_OK, EXIT_DRIFT = 0, 1


def normalize_newlines(text: str) -> str:
    """把文本的换行统一成 LF（TD-74 的那一处实现：`--check` 读入即归一化）。

    存在理由：本仓 `core.autocrlf=true` ⇒ git 在 Windows 工作区把**入库的 LF** 语料
    checkout 成 **CRLF**，而 `--write` 按 `\\n` 落盘。若 `--check` 拿「读入原文」与
    「渲染结果」逐字节比，就会**对同一逻辑内容恒报不一致** ⇒ 真漂移与假红无法区分
    （守卫恒红 = 等于没有守卫）。

    只折叠 `\\r\\n` / `\\r` → `\\n`，**保留原文本是否以换行结尾**：末尾少一个换行仍算漂移，
    不放松 `--write` 的落盘形态。
    """
    body = "\n".join(text.splitlines())
    if text.endswith(("\n", "\r")):
        body += "\n"
    return body


#: `obstaclePoints` 形态判据的角度容差（弧度）。
#:
#: **不是**票面写的 `1e-6`，原因是数学上不可达：原版与本实现都把顶点序列化成
#: **4 位小数文本**（`roundDouble(v, 4)`）⇒ 坐标被量化到 `1e-4 m`。半径 `r` 处由该量化
#: 引入的极角误差上界约 `(1e-4/2)/r`；`r` 最小为 `0.7·size`，本语料的 shape case
#: `size = 5` ⇒ `r_min = 3.5` ⇒ 上界 `1.43e-5 rad`。实测原版 P9 多边形（另一份采集）
#: 最大角度偏差 **1.19e-5 rad**，印证该量级。
#: ⇒ 取 `1e-4 rad`（约 7 倍余量）：仍远严于「角度等分」这一不变量本身的判据力
#: （若原版真的加了抖动，偏差会到 0.01~0.1 rad 量级，1e-4 一个都不会漏）。
ANGLE_TOL_RAD = 1e-4

#: 半径判据的相对容差（4 位小数舍入在 `r ≈ 6.5` 处约 `7e-5 m`，相对 `1.1e-5`）。
RADIUS_TOL_REL = 1e-4


def _plan_case(
    pid: str,
    cid: str,
    mode: str,
    kind: str,
    covers: list[str],
    *,
    setup: list[dict[str, Any]] | None = None,
    expected_diff: str = "",
    expect_prefix: str = "",
    note: str = "",
    shape: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """一条派生计划的**结构性**声明（**不含任何响应字面量** —— `expected` 由实测填）。"""
    entry: dict[str, Any] = {
        "id": cid,
        "probe_id": pid,
        "mode": mode,
        "kind": kind,
        "covers": covers,
    }
    if setup:
        entry["setup"] = setup
    if expected_diff:
        entry["expected_diff"] = expected_diff
    if expect_prefix:
        entry["expect_prefix"] = expect_prefix
    if note:
        entry["note"] = note
    if shape:
        entry["shape"] = shape
    return entry


#: 探针 `start` 后的固定前置：本族两条命令都作用在**同一个** `start` 会话上。
#: `setup` 里的命令就是原版序列本身（加落石），`params` 取自实测记录（不是手写）。
_SETUP_ROCK1 = [{"cmd": "addObstacle", "probe_id": "P5_add_rock"}]
_SETUP_ROCK2 = [
    {"cmd": "addObstacle", "probe_id": "P5_add_rock"},
    {"cmd": "addObstacle", "probe_id": "P10_add_rock2"},
]
_SETUP_ROCK_NEG = [{"cmd": "addObstacle", "probe_id": "P12_add_rock_then_center"}]

#: 派生计划：**哪些实测 case 进语料 + 各自的口径**。
#:
#: `mode` 选择规则（票面契约 B）：
#: * 含 `obstaclePoints` ⇒ `shape`（两侧形状必然不同：原版 `Math.random()` vs 本仓 LCG）
#: * 含 `obstacleType` / `obstacleCenterPoint` 的 JSON ⇒ `json_semantic`
#: * 纯文本成功串与全部错误串 ⇒ `exact`
PLAN: list[dict[str, Any]] = [
    # ---------------------------------------------------------------- 读侧：空列表四形态
    _plan_case("P1_empty_valid_attrs", "empty_list_valid_attr", "exact", "success",
               ["read_empty_list"]),
    _plan_case("P2_empty_unknown_attr", "empty_list_unknown_attr_skipped", "exact", "success",
               ["empty_list_zero_validation"]),
    _plan_case("P3a_attrs_is_string", "attrs_is_string_rejected", "exact", "negative",
               ["attributes_not_list"]),
    _plan_case("P3b_attrs_is_number", "attrs_is_number_rejected", "exact", "negative",
               ["attributes_not_list"]),
    _plan_case("P4_attrs_has_nonstring", "attrs_has_nonstring_rejected", "exact", "negative",
               ["attributes_non_string"]),
    _plan_case("P13_missing_attrs", "attrs_missing_key_rejected", "exact", "negative",
               ["attributes_missing_key"],
               note="源码推断未实测项（CONSENSUS §5.2 U2）；T-501c 起改为在线实测"),

    # ---------------------------------------------------------------- 加落石 + 三属性回读
    _plan_case("P5_add_rock", "add_rock_success", "exact", "success", ["add_rock"]),
    _plan_case("P9_read_after_1_rock", "read_three_attributes", "shape", "success",
               ["three_attributes", "points_shape"],
               setup=_SETUP_ROCK1,
               shape={"size": 5.0, "center": [100.0, 200.0]},
               note="含 obstaclePoints ⇒ shape 模式（只在形态上比，不逐位比）"),
    _plan_case("P9b_read_type_only", "read_type_only", "json_semantic", "success",
               ["obstacle_type_luoshi"], setup=_SETUP_ROCK1),

    # ---------------------------------------------------------------- 第 2 块：id 顶替
    _plan_case("P10_add_rock2", "add_second_rock_success", "exact", "success",
               ["add_rock_twice"], setup=_SETUP_ROCK1),
    _plan_case("P11_read_after_2_rocks", "two_rocks_single_key_second_value", "json_semantic",
               "success", ["rock0_overwrite"], setup=_SETUP_ROCK2,
               note="顶替契约：列表 2 项但 Map 只剩 Rock_0、值为**第 2 块**"),

    # ---------------------------------------------------------------- 族内失败两条
    _plan_case("P6_add_collapse", "add_collapse_not_implemented", "exact", "negative",
               ["collapse_not_implemented"]),
    _plan_case("P7_add_unknown_type", "add_unknown_type", "exact", "negative",
               ["unknown_type_name"]),

    # ---------------------------------------------------------------- 坐标原样
    _plan_case("P12_add_rock_then_center", "add_negative_coord_success", "exact", "success",
               ["negative_coordinates"]),
    _plan_case("P12b_read_center", "negative_coord_roundtrip", "json_semantic", "success",
               ["negative_coordinates"], setup=_SETUP_ROCK_NEG),

    # ---------------------------------------------------------------- 关连接四条 ⇒ D3
    # 原版对缺必填键 **NPE/NumberFormatException 直接关连接、无串可抄**（实测 4/4）⇒
    # 本实现按裁决 D3 返回 `请求失败：<键名>不是数字类型`。`expect_prefix` 保证
    # 白名单只放行「确实以该前缀开头」的差异，吞不掉普通差异。
    _plan_case("P8a_missing_size", "add_missing_size_d3", "exact", "negative",
               ["missing_size"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P8b_size_not_number", "add_size_not_number_d3", "exact", "negative",
               ["size_not_number"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P8c_missing_x", "add_missing_x_d3", "exact", "negative",
               ["missing_x"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P8d_missing_y", "add_missing_y_d3", "exact", "negative",
               ["missing_y"], expected_diff="D3", expect_prefix="请求失败："),
    # `type` 缺失：原版亦关连接（本票 P8e 实测确认，把 CONSENSUS §5.2 U1 从推断变事实）
    _plan_case("P8e_missing_type", "add_missing_type_d3", "exact", "negative",
               ["missing_type"], expected_diff="D3", expect_prefix="请求失败：",
               note="原版关连接（T-501c 实测 P8e）；本实现自定 `请求失败：type不是字符串类型`"),
]

#: 语料 `meta` 自述块（本票新增；`m2_parity_diff.py` 的语料驱动入口全部认这些键）。
META: dict[str, Any] = {
    "title": "T-501c 黄金响应对拍：M5 障碍物族 2 条命令（真 socket）",
    "feature": "M5 障碍物族 2 条命令（addObstacle / getAllObstaclesInfo）的黄金响应语料",
    "ticket": "T-501c",
    "source_of_truth": (
        "tools/golden/m5_obstacles/orig_responses.json（tools/m5_probe.py 在线采集原版 jar "
        "的全部 raw；`obstaclePoints` 的形状因原版用 Math.random() 而**每次采集不同**，"
        "故语料对该字段只做形态比对）"
    ),
    "generated_from": (
        "tools/golden/m5_obstacles/derive_corpus.py（按 PLAN 表机械搬运实测 raw；"
        "脚本内不含任何响应字面量 ⇒ 改原版响应必须重跑 --write，语料才会变）"
    ),
    "net": (
        r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"
    ),
    "net_note": (
        "**外部资产，不复制入库**（沿用 M4 既有做法）：该路网属训练程序（base64 包装的 XML），"
        "复制进 tools/golden/ 会重复入库 21 KB 二进制；`meta.net` 逐字沿用原版 `start` 的入参路径。"
        "重建语料时须保证该路径存在（SHA256 记在 .scratch/m5-obstacles/evidence/T-501c.md）。"
    ),
    "step": 0.1,
    "port": 7038,
    "log": "runs/m5_parity_diff.log",
    "commands": ["addObstacle", "getAllObstaclesInfo"],
    "required_covers": [
        "read_empty_list",
        "empty_list_zero_validation",
        "attributes_not_list",
        "attributes_non_string",
        "attributes_missing_key",
        "add_rock",
        "three_attributes",
        "points_shape",
        "obstacle_type_luoshi",
        "add_rock_twice",
        "rock0_overwrite",
        "collapse_not_implemented",
        "unknown_type_name",
        "negative_coordinates",
        "missing_size",
        "size_not_number",
        "missing_x",
        "missing_y",
        "missing_type",
    ],
    "min_negatives": 11,
    "require_success_per_command": True,
    "coverage_note": (
        "**已知缺口（唯一一处）**：`addObstacle{type: 5}`（`type` 是**非字符串**而非缺失）"
        "**不进本语料**。理由两条：① 原版对该输入**不关连接** —— `p.get(\"type\").toString()` "
        "对数字会成功，落到 `添加障碍物失败：未知的障碍物类型: 5.0`，故它不落在 D3 的"
        "「原版 NPE 关连接、无串可抄」理由范围内，用 D3 放行属越权；② 新增白名单键会破坏 "
        "`m2_parity_diff.py::run_self_test` 的「白名单恰为 D2/D3/M4A 三键」精确相等断言。"
        "⇒ 该差异**只由单元测试承载**（`src/obstacle_api.rs::non_string_type_is_request_failure`），"
        "此处如实登记、不硬凑。另：`obstaclePoints` 只做形态比对（原版用 Math.random()，"
        "两侧形状本来不同），判据见 m2_parity_diff.py::compare_shape。"
    ),
    "reset": [],
}


def _load_probe(path: str) -> dict[str, dict[str, Any]]:
    """读探针采集产物，返回 `{probe_id: case}`（缺文件抛 `RuntimeError`）。"""
    try:
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
    except OSError as exc:
        raise RuntimeError(f"读不到探针产物 {path}：{exc}（先跑 python tools/m5_probe.py）") from exc
    cases = doc.get("cases")
    if not isinstance(cases, list) or not cases:
        raise RuntimeError(f"探针产物结构异常（缺 cases 数组或为空）：{path}")
    return {str(c.get("id", "")): c for c in cases}


def _expected_for(entry: dict[str, Any], probe: dict[str, dict[str, Any]]) -> Any:
    """取该 case 的期望值：白名单类（`D3`）为 `None`，其余**原样**取实测 `raw`。

    `json_semantic` / `shape` 两种模式把 `raw` **解析成 JSON 树**再放进语料
    （`m2_parity_diff.py` 的这两个比较器都接受已解析的 dict/list）；
    `exact` 保持原文字符串（**逐字**判据，见 `compare_exact`）。
    """
    pid = entry["probe_id"]
    if pid not in probe:
        raise RuntimeError(f"探针产物里没有 case {pid}（检查 PLAN 与采集是否同批）")
    rec = probe[pid]
    if entry.get("expected_diff"):
        # 原版对这些输入关连接 ⇒ 无串可抄；一旦采集到串，说明假设变了，必须人工复核。
        if rec.get("conn") != "CLOSED" or rec.get("raw") is not None:
            raise RuntimeError(
                f"{pid} 标了 {entry['expected_diff']} 但实测未关连接"
                f"（conn={rec.get('conn')!r}, raw={rec.get('raw')!r}）—— 白名单前提不成立"
            )
        return None
    raw = rec.get("raw")
    if raw is None:
        raise RuntimeError(f"{pid} 实测无响应但未标白名单（conn={rec.get('conn')!r}）")
    if entry["mode"] == "exact":
        return raw
    return json.loads(raw)


def _setup_for(entry: dict[str, Any], probe: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    """把 `PLAN` 里的 `setup` 声明（按 `probe_id`）解析成真实命令 + 入参（入参也来自实测）。"""
    out: list[dict[str, Any]] = []
    for step in entry.get("setup") or []:
        pid = step["probe_id"]
        if pid not in probe:
            raise RuntimeError(f"setup 引用了不存在的探针 case {pid}")
        out.append({"cmd": probe[pid]["function"], "params": probe[pid].get("params") or {}})
    return out


def build_corpus(probe_path: str = _SRC) -> dict[str, Any]:
    """按 `PLAN` + 实测产物造出整份语料（返回 dict，不落盘）。"""
    probe = _load_probe(probe_path)
    cases: list[dict[str, Any]] = []
    for entry in PLAN:
        case: dict[str, Any] = {
            "id": entry["id"],
            "cmd": probe[entry["probe_id"]]["function"],
            "params": probe[entry["probe_id"]].get("params") or {},
            "mode": entry["mode"],
            "kind": entry["kind"],
            "expected": _expected_for(entry, probe),
            "covers": list(entry["covers"]),
        }
        setup = _setup_for(entry, probe)
        if setup:
            case["setup"] = setup
        for key in ("expected_diff", "expect_prefix", "note", "shape"):
            if entry.get(key):
                case[key] = entry[key]
        cases.append(case)
    return {"meta": dict(META), "cases": cases}


def _render(corpus: dict[str, Any]) -> str:
    """序列化成入库文本（`indent=2` + 尾随换行，便于 git diff 逐行读）。"""
    return json.dumps(corpus, ensure_ascii=False, indent=2) + "\n"


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。`--check` 漂移返回 1；`--write` 写回；`--print` 打到 stdout。"""
    ap = argparse.ArgumentParser(
        description="从原版实测响应机械派生 m5 对拍语料（脚本内无响应字面量）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true", help="校验语料与实测一致（不一致 exit 1）")
    g.add_argument("--write", action="store_true", help="重新生成语料")
    g.add_argument("--print", dest="do_print", action="store_true", help="打印将生成的语料到 stdout")
    ap.add_argument("--src", default=_SRC, help="探针采集产物路径")
    ap.add_argument("--out", default=_OUT, help="语料输出路径")
    args = ap.parse_args(argv)

    try:
        corpus = build_corpus(args.src)
    except RuntimeError as exc:
        print(f"派生失败：{exc}", file=sys.stderr)
        return EXIT_DRIFT
    text = _render(corpus)

    if args.do_print:
        sys.stdout.write(text)
        return EXIT_OK

    if args.write:
        with open(args.out, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        print(f"已写入 {args.out}（{len(corpus['cases'])} cases）")
        return EXIT_OK

    # --check：归一化换行后逐字比（任何手工改动都会被这里抓到；TD-74 的修法）
    try:
        with open(args.out, encoding="utf-8", newline="") as fh:
            current = fh.read()
    except OSError as exc:
        print(f"读不到语料 {args.out}：{exc}（先跑 --write）", file=sys.stderr)
        return EXIT_DRIFT
    current, text = normalize_newlines(current), normalize_newlines(text)
    if current != text:
        # 给出第一条差异位置，便于定位（不打印全文，避免刷屏）
        for i, (a, b) in enumerate(zip(current, text)):
            if a != b:
                print(
                    f"语料与实测不一致：第 {i} 字节起不同\n"
                    f"  语料：…{current[max(0, i-40):i+40]!r}…\n"
                    f"  实测：…{text[max(0, i-40):i+40]!r}…",
                    file=sys.stderr,
                )
                break
        else:
            print(
                f"语料与实测长度不同：语料 {len(current)} 字节 / 实测 {len(text)} 字节",
                file=sys.stderr,
            )
        print("跑 --write 重算", file=sys.stderr)
        return EXIT_DRIFT
    print(f"语料与实测一致（{len(corpus['cases'])} cases）")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
