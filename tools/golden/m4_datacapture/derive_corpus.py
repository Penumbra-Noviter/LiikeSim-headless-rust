#!/usr/bin/env python
"""derive_corpus.py —— 从 `orig_responses.json` **机械搬运** M4 对拍语料（T-416 AC2）。

为什么需要这个脚本
------------------
AC2 要求「两份对拍语料的每个 case 的 `raw` 与证据里对应请求的响应**逐字相同**，
派生过程有可复跑脚本」。三十多条响应里有中文错误串、含标点的 Java List 文本、
键序不同的 JSON —— 手抄必然出错，且错在哪里无法复核。所以本脚本把「哪个相位的第几条
调用 → 哪个 case」写成**声明表**（`DCP_CASES` / `DCP_EDGE_CASES` / `EMPTY_CASES`），
`expected` 一律按 `(相位, 段, 下标)` 从 `orig_responses.json` 里现取，**本文件不出现
任何响应字面量**（`--self-test` 第 2 条就是这条性质的机械证明：改源文件的 raw，
生成结果跟着变）。

为什么读 `orig_responses.json` 而不是 `.scratch/.../orig_m4_probe.json`
---------------------------------------------------------------------
`.scratch/` 在 `.gitignore` 里（`/.scratch`）。`orig_responses.json` 是它的**逐字节副本**
（AC1：SHA256 相等），入库后 clone 下来也能重跑派生；若直接读 `.scratch/`，「可复跑」
就只在提交者的机器上成立，那正是本项目 M2 与 TD-39 的同族教训。

口径（票面 §「语料清单」+ AC2）
------------------------------
- **只收静态量**：`timeline` / `interval_sweep` 是随 `simulationTime` 变化的实测记录
  （`interval_sweep` 在 `time=40` 取值，`timeline` 是 0.1 s 一行的推移），都不进语料。
  可取的范围只有两个**逐请求静态探针**段：`calls` 与 `edge_cases`。
- `params`: 证据里为 `null` 的落成 `{}`（协议客户端发 `clientParameter: {}`；这两个命令
  的响应与参数无关）。`raw` **不做任何加工**，原样作为 `expected`。
- **相位/条目取舍**（票面 §3.3 + AC6 的「预期不一致只允许一条」）：
  - `with_dcp.calls`：20 条全部收（含重复探针，不挑拣）；
  - `with_dcp.edge_cases[0..10]`：11 条全部收（含 `getMultiple [] ⇒ {}` 唯一成功路径、
    R-c 的两条判别对、`getAll` 的 0 段校验）；
  - `with_dcp.edge_cases[11]`：**排除**。它是 `interval` 缺失路径 —— 原版**关连接**
    （`raw=null`、`error=ConnectionError('socket 关闭')`），本实现返错误串且不断连接
    （共识 §2.2 / 交接 §2.7「不可比，记录不修」）⇒ 无法对拍。排除的是**不可比**，
    不是不方便的值：`--self-test` 有一条断言盯着它的形状（若哪天它变成可用样本，自检转红）。
  - `cross_insert_17_then_5.calls[0]`：1 条，`[17, 5, 7, 8, 9, 30]` 是**跨 `start` 累积残留**
    ⇒ 登记白名单 `M4A`（理由只写在 `tools/m2_parity_diff.py::EXPECTED_DIFFS`，避免双份维护）；
  - `cross_insert_5_then_17`：响应与上一条**逐字相同**，不重复立 case（原样留在
    `orig_responses.json` 里溯源）；
  - `sparse_ids`：`[5, 7, 8, 9, 30]` 与累积残留同类（`7/8/9` 来自上一个路网），
    **不进对拍语料** —— 它会让「预期不一致」变成两条，与 AC6 冲突；
    对应路网 `m4_with_dcp_sparse.xml` 仍入库，用途是**观察记录**（票面语料清单原话）。
- `m4_empty.json` 取自 `baseline_no_dcp` 相位：该相位原版跑的是训练程序的
  `ramp_merge_2_zadao_highM.xml`（无 `<dataCapturePoints>` ⇒ 采集点表为空），
  故 `meta.net` **逐字沿用证据里 `start` 的入参路径**，不另造路网。

用法
----
    python tools/golden/m4_datacapture/derive_corpus.py --check     # 只核对（默认，不改文件）
    python tools/golden/m4_datacapture/derive_corpus.py --write     # 重新生成两份语料
    python tools/golden/m4_datacapture/derive_corpus.py --self-test # 派生性质自检（不写文件）

退出码：0 一致 / 通过；1 与仓库里的语料不符（`--check`）或自检失败；2 环境/输入异常。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

__all__ = [
    "DCP",
    "EMPTY",
    "CaseSpec",
    "CorpusSpec",
    "build_corpus",
    "derive",
    "extract_section",
    "main",
    "run_self_test",
]

#: 采集点族 4 条命令（与 `src/detector_api.rs::dispatch` 的认领集合同源；spec §6）。
DETECTOR_COMMANDS: tuple[str, ...] = (
    "getDataCaptureIdList",
    "getSingleDataCaptureInfo",
    "getMultipleDataCapturesInfo",
    "getAllDataCapturesInfo",
)

#: 可取值的两个**逐请求静态探针**段（`timeline` / `interval_sweep` 是时变记录，禁止取值）。
STATIC_SECTIONS: tuple[str, ...] = ("calls", "edge_cases")

EXIT_OK, EXIT_DIFF, EXIT_ENV = 0, 1, 2


@dataclass(frozen=True)
class CaseSpec:
    """一条 case 的**元数据**（不含 `raw`：响应文本只从源语料取）。"""

    id: str
    mode: str
    kind: str
    covers: tuple[str, ...] = ()
    expected_diff: str = ""
    expect_prefix: str = ""
    note: str = ""


@dataclass(frozen=True)
class CorpusSpec:
    """一份对拍语料：输出文件名 + `meta` + 「(相位, 段, 下标) → case 元数据」声明表。"""

    filename: str
    meta: dict[str, Any]
    plan: tuple[tuple[str, str, int, CaseSpec], ...] = ()

    @property
    def ids(self) -> list[str]:
        """本语料全部 case 的 id（供 `--self-test` 查重）。"""
        return [spec.id for _phase, _section, _i, spec in self.plan]


# --------------------------------------------------------------------------- 声明表
#: AC6：带采集点路网（`tools/golden/m4_datacapture/m4_with_dcp.xml`）的主探针段。
DCP_CASES: tuple[tuple[str, str, int, CaseSpec], ...] = (
    ("with_dcp", "calls", 0, CaseSpec(
        "dcp_id_list", "set_text", "success", ("id_list_nonempty",),
        note="原版顺序来自 HashMap.keySet()（容量依赖，非契约）⇒ 只按集合比")),
    ("with_dcp", "calls", 1, CaseSpec(
        "dcp_all_returns_empty_object", "json_semantic", "success", ("all_always_empty",),
        note="退化命令恒 `{}`（spec §8.4：表恒空 + 循环前 0 段校验）")),
    ("with_dcp", "calls", 2, CaseSpec(
        "dcp_single_dc7_interval1_time0", "exact", "negative", ("single_interval_gt_time",))),
    ("with_dcp", "calls", 3, CaseSpec(
        "dcp_single_dc8_interval1_time0", "exact", "negative", ("single_interval_gt_time",))),
    ("with_dcp", "calls", 4, CaseSpec(
        "dcp_single_dc9_interval1_time0", "exact", "negative", ("single_interval_gt_time",))),
    ("with_dcp", "calls", 5, CaseSpec(
        "dcp_single_dc7_interval0", "exact", "negative", ("single_interval_non_positive",))),
    ("with_dcp", "calls", 6, CaseSpec(
        "dcp_single_dc7_interval_negative", "exact", "negative",
        ("single_interval_non_positive",))),
    ("with_dcp", "calls", 7, CaseSpec(
        "dcp_single_dc7_interval1_time0_repeat", "exact", "negative", ("single_interval_gt_time",),
        note="原版重复探针（与下标 2 同入参）⇒ 机械保留，作为「未挑拣」的证据")),
    ("with_dcp", "calls", 8, CaseSpec(
        "dcp_single_dc7_interval_huge", "exact", "negative", ("single_interval_gt_time",))),
    ("with_dcp", "calls", 9, CaseSpec(
        "dcp_multiple_7_8", "exact", "negative", ("multiple_nonempty_always_error",),
        note="两个 id 都真实存在也照样报「不存在」（spec §6.3 退化语义）")),
    ("with_dcp", "calls", 10, CaseSpec(
        "dcp_multiple_7_999", "exact", "negative", ("multiple_nonempty_always_error",))),
    ("with_dcp", "calls", 11, CaseSpec(
        "dcp_single_unknown_attribute", "exact", "negative", ("single_unknown_attribute",),
        note="冒号后**一个空格**（`未知数据采集点参数请求: nope`）")),
    ("with_dcp", "calls", 12, CaseSpec(
        "dcp_single_attributes_not_list", "exact", "negative", ("single_attributes_not_list",))),
    ("with_dcp", "calls", 13, CaseSpec(
        "dcp_single_edge_lane", "json_semantic", "success", ("single_lazy_eval",),
        note="time=0 也照常返回：edgeId/laneId 不查 interval（惰性求值）")),
    ("with_dcp", "calls", 14, CaseSpec(
        "dcp_single_lane_edge_key_order", "json_semantic", "success", ("single_key_order",),
        note="入参属性换序 ⇒ 输出键序换序；键序不参与比较（json_semantic）")),
    ("with_dcp", "calls", 15, CaseSpec(
        "dcp_single_vehicle_number_first", "exact", "negative", ("single_lazy_eval",),
        note="先 vehicleNumber 后 laneId ⇒ 触发段5（惰性只跳过 edgeId/laneId）")),
    ("with_dcp", "calls", 16, CaseSpec(
        "dcp_single_lane_vehicle_number", "exact", "negative", ("single_lazy_eval",))),
    ("with_dcp", "calls", 17, CaseSpec(
        "dcp_single_avg_speed_edge", "exact", "negative", ("single_lazy_eval",))),
    ("with_dcp", "calls", 18, CaseSpec(
        "dcp_single_edge_only", "json_semantic", "success", ("single_lazy_eval",))),
    ("with_dcp", "calls", 19, CaseSpec(
        "dcp_single_attributes_empty", "json_semantic", "success", ("single_attributes_empty",),
        note="空属性表 ⇒ `{}`（不是错误串）")),
)

#: `with_dcp.edge_cases[0..10]`：原版的静态边界探针（R-c 判别对、退化命令 0 段校验、唯一成功路径）。
DCP_EDGE_CASES: tuple[tuple[str, str, int, CaseSpec], ...] = (
    ("with_dcp", "edge_cases", 0, CaseSpec(
        "dcp_multiple_empty_list", "json_semantic", "success", ("multiple_empty_list_empty_obj",),
        note="`[]` ⇒ `{}`：`getMultipleDataCapturesInfo` 的**唯一成功路径**（非空恒报错）")),
    ("with_dcp", "edge_cases", 1, CaseSpec(
        "dcp_multiple_idlist_not_list", "exact", "negative", ("multiple_idlist_not_list",))),
    ("with_dcp", "edge_cases", 2, CaseSpec(
        "dcp_multiple_idlist_non_number", "exact", "negative", ("multiple_idlist_non_number",))),
    ("with_dcp", "edge_cases", 3, CaseSpec(
        "dcp_all_interval_zero", "json_semantic", "success", ("all_zero_precheck",),
        note="interval=0 也 `{}`：退化命令**循环前 0 段校验**（若复用 getSingle 的校验链会报错）")),
    ("with_dcp", "edge_cases", 4, CaseSpec(
        "dcp_all_attributes_not_list", "json_semantic", "success", ("all_zero_precheck",),
        note="attributes 是字符串也 `{}`：同一条 0 段校验")),
    ("with_dcp", "edge_cases", 5, CaseSpec(
        "dcp_single_missing_dc_first", "exact", "negative", ("single_missing_dcp",),
        note="interval=-5 也先报「不存在」⇒ **存在性校验在 interval 校验之前**")),
    ("with_dcp", "edge_cases", 6, CaseSpec(
        "dcp_single_attrs_not_list_negative_interval", "exact", "negative",
        ("single_attributes_not_list",))),
    ("with_dcp", "edge_cases", 7, CaseSpec(
        "dcp_single_attrs_non_string_one", "exact", "negative", ("single_attributes_non_string",))),
    ("with_dcp", "edge_cases", 8, CaseSpec(
        "dcp_single_attrs_non_string_mixed", "exact", "negative",
        ("single_attributes_non_string",))),
    ("with_dcp", "edge_cases", 9, CaseSpec(
        "dcp_single_full_precheck_before_interval", "exact", "negative",
        ("single_full_precheck_before_interval",),
        note="R-c 判别对①：`[\"vehicleNumber\", 7]` + interval=-5 ⇒ **非字符串先报**（全量预检在前）")),
    ("with_dcp", "edge_cases", 10, CaseSpec(
        "dcp_single_interval_before_lazy", "exact", "negative",
        ("single_full_precheck_before_interval",),
        note="R-c 判别对②：`[\"vehicleNumber\", \"edgeId\"]` + interval=-5 ⇒ interval 先报")),
)

#: `cross_insert_17_then_5` 的唯一样本：**跨 `start` 累积残留**。
#: 只登记一条（同响应的第二个相位不重复立 case）⇒ 预期不一致恰好 1 条（AC6）。
DCP_RESIDUE_CASES: tuple[tuple[str, str, int, CaseSpec], ...] = (
    ("cross_insert_17_then_5", "calls", 0, CaseSpec(
        "dcp_id_list_cross_start_residue", "set_text", "success", ("accumulation_residue",),
        expected_diff="M4A", expect_prefix="[",
        note="累积残留 + HashMap 桶序（理由见 m2_parity_diff.EXPECTED_DIFFS['M4A']）；"
             "前缀断言只为防「返回错误串也算白名单放行」")),
)

#: 明确**排除**的条目（不是不便，是不可比）。`--self-test` 盯着它的形状。
#: `interval` 缺失 ⇒ 原版 NPE 直接关 socket；本实现返错误串且不断连接（共识 §2.2 / 交接 §2.7）。
EXCLUDED: tuple[tuple[str, str, int, str], ...] = (
    ("with_dcp", "edge_cases", 11, "interval 缺失：原版关连接、本实现返错误串 ⇒ 不可比（记录不修）"),
)

DCP = CorpusSpec(
    filename="m4_dcp.json",
    meta={
        "title": "T-416 黄金响应对拍：M4 检测器族 4 条命令（带数据采集点路网 · 真 socket）",
        "feature": "M4 检测器族 4 条命令的黄金响应语料（带采集点路网 m4_with_dcp.xml）",
        "ticket": "T-416",
        "source_of_truth": "tools/golden/m4_datacapture/orig_responses.json"
                           "（= .scratch/m4-datacapture/evidence/orig_m4_probe.json 的逐字节副本，"
                           "SHA256 相等；全部 raw 为原版 jar 在线实测）",
        "generated_from": "tools/golden/m4_datacapture/derive_corpus.py"
                          "（机械搬运 phase=with_dcp 的 calls 全 20 条 + edge_cases 前 11 条 "
                          "+ cross_insert_17_then_5 的 1 条；未新增任何未实测值、未手工改写任何 raw）",
        "net": "tools/golden/m4_datacapture/m4_with_dcp.xml",
        "net_note": "base64 包装（原版 `start` 只吃 base64，E11）；入库副本来自 runs/m4_with_dcp.xml",
        "step": 0.1,
        "port": 7036,
        "log": "runs/m4_parity_diff_dcp.log",
        "commands": list(DETECTOR_COMMANDS),
        "required_covers": [
            "id_list_nonempty",
            "all_always_empty",
            "single_interval_gt_time",
            "single_interval_non_positive",
            "multiple_nonempty_always_error",
            "multiple_empty_list_empty_obj",
            "multiple_idlist_not_list",
            "multiple_idlist_non_number",
            "all_zero_precheck",
            "single_unknown_attribute",
            "single_attributes_not_list",
            "single_attributes_non_string",
            "single_missing_dcp",
            "single_lazy_eval",
            "single_key_order",
            "single_attributes_empty",
            "single_full_precheck_before_interval",
            "accumulation_residue",
        ],
        "min_negatives": 22,
        "coverage_note": "`with_dcp.edge_cases[11]`（`interval` 缺失）**排除**：原版 NPE 关连接、"
                         "本实现返错误串 ⇒ 不可比，不作为负例（共识 §2.2 / 交接 §2.7）。"
                         "`sparse_ids` 相位的 `[5, 7, 8, 9, 30]` 与 `M4A` 同类（跨 start 累积），"
                         "但与 AC6「预期不一致只允许一条」冲突 ⇒ 不进语料，原样留在 orig_responses.json。"
                         "`timeline` / `interval_sweep` 是随步数变化的实测记录 ⇒ 一律不进语料（AC2）。",
    },
    plan=DCP_CASES + DCP_EDGE_CASES + DCP_RESIDUE_CASES,
)

EMPTY = CorpusSpec(
    filename="m4_empty.json",
    meta={
        "title": "T-416 黄金响应对拍：M4 检测器族 4 条命令（无数据采集点路网 · 真 socket）",
        "feature": "M4 检测器族 4 条命令的黄金响应语料"
                   "（空采集点表：训练程序 ramp_merge_2_zadao_highM.xml）",
        "ticket": "T-416",
        "source_of_truth": "tools/golden/m4_datacapture/orig_responses.json（同上）；"
                           "取自 phase=baseline_no_dcp 的 4 条实测",
        "generated_from": "tools/golden/m4_datacapture/derive_corpus.py"
                          "（机械搬运 phase=baseline_no_dcp 全部 4 条，未手工改写任何 raw）",
        "net": "D:\\Desktop\\ai-course\\高速公路_RSU_学生版（本科）\\训练程序\\roadNet"
               "\\ramp_merge_2_zadao_highM.xml",
        "net_note": "**逐字沿用证据里 `start` 的入参路径**（该路网无 <dataCapturePoints> ⇒ "
                    "采集点表为空）。与 M2 语料同一份训练程序资产，故本语料不自带副本"
                    "（不把外部资产复制进仓库）；base64 包装。",
        "step": 0.1,
        "port": 7037,
        "log": "runs/m4_parity_diff_empty.log",
        "commands": list(DETECTOR_COMMANDS),
        "required_covers": [
            "id_list_empty",
            "all_always_empty",
            "single_missing_dcp",
            "multiple_missing_dcp",
        ],
        "min_negatives": 2,
        "require_success_per_command": False,
        "coverage_note": "空采集点表下 `getSingle` / `getMultiple` **结构上不可能**有成功路径"
                         "（任何 id 都不存在）⇒ 各只剩错误串；`getMultiple` 的空列表 ⇒ `{}` 已由 "
                         "`m4_dcp.json` 的 `dcp_multiple_empty_list` 覆盖。",
    },
    plan=(
        ("baseline_no_dcp", "calls", 0, CaseSpec(
            "empty_id_list", "set_text", "success", ("id_list_empty",),
            note="无 <dataCapturePoints> ⇒ 空表 ⇒ `[]`")),
        ("baseline_no_dcp", "calls", 1, CaseSpec(
            "empty_all_returns_empty_object", "json_semantic", "success", ("all_always_empty",),
            note="interval=5、time=0 也照常 `{}`：退化命令循环前 0 段校验")),
        ("baseline_no_dcp", "calls", 2, CaseSpec(
            "empty_single_dc7_missing", "exact", "negative", ("single_missing_dcp",),
            note="**存在性校验在时间校验之前**（interval=5 > time=0 却报「不存在」）")),
        ("baseline_no_dcp", "calls", 3, CaseSpec(
            "empty_multiple_7_8_missing", "exact", "negative", ("multiple_missing_dcp",))),
    ),
)

CORPORA: tuple[CorpusSpec, ...] = (DCP, EMPTY)


# --------------------------------------------------------------------------- 派生
def extract_section(phases: Any, phase: str, section: str) -> list[dict[str, Any]]:
    """取源语料里某个相位的某个**静态探针段**（缺相位/缺段 ⇒ `RuntimeError`）。

    只允许 `STATIC_SECTIONS`（`calls` / `edge_cases`）：`timeline` / `interval_sweep`
    是随步数变化的实测记录，AC2 明令不进语料 —— 结构上取不到比事后过滤可靠。
    """
    if section not in STATIC_SECTIONS:
        raise RuntimeError(f"段 {section!r} 不是可取值段（只允许 {STATIC_SECTIONS}）")
    if not isinstance(phases, list):
        raise RuntimeError("源语料必须是相位数组")
    for item in phases:
        if isinstance(item, dict) and item.get("phase") == phase:
            rows = item.get(section)
            if not isinstance(rows, list):
                raise RuntimeError(f"相位 {phase!r} 缺 {section} 数组")
            return rows
    raise RuntimeError(f"源语料里没有相位 {phase!r}")


def build_corpus(spec: CorpusSpec, phases: Any) -> dict[str, Any]:
    """按声明表生成一份语料字典（`expected` 从源语料现取，本函数不含响应字面量）。"""
    cache: dict[tuple[str, str], list[dict[str, Any]]] = {}
    cases: list[dict[str, Any]] = []
    for phase, section, index, case in spec.plan:
        rows = cache.setdefault((phase, section), extract_section(phases, phase, section))
        if index >= len(rows):
            raise RuntimeError(f"{phase}.{section} 只有 {len(rows)} 条，缺下标 {index}")
        call = rows[index]
        raw = call.get("raw")
        if not isinstance(raw, str) or not raw:
            raise RuntimeError(f"{phase}.{section}[{index}] 的 raw 不是非空字符串：{raw!r}")
        entry: dict[str, Any] = {
            "id": case.id,
            "cmd": str(call.get("function") or ""),
            "params": call.get("params") or {},
            "mode": case.mode,
            "kind": case.kind,
            "expected": raw,
        }
        if case.covers:
            entry["covers"] = list(case.covers)
        if case.expected_diff:
            entry["expected_diff"] = case.expected_diff
        if case.expect_prefix:
            entry["expect_prefix"] = case.expect_prefix
        if case.note:
            entry["note"] = case.note
        cases.append(entry)
    return {"meta": json.loads(json.dumps(spec.meta, ensure_ascii=False)), "cases": cases}


def derive(src: Path) -> dict[str, dict[str, Any]]:
    """读源语料，返回 `{文件名: 语料字典}`（不落盘）。"""
    try:
        phases = json.loads(src.read_text(encoding="utf-8"))
    except OSError as exc:
        raise RuntimeError(f"读不到源语料 {src}：{exc}") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"源语料不是合法 JSON：{src}（{exc}）") from exc
    return {spec.filename: build_corpus(spec, phases) for spec in CORPORA}


# --------------------------------------------------------------------------- 自检
def run_self_test(src: Path, log: Any = print) -> int:
    """派生性质自检：每条都是**会失败**的断言（不是恒真式）。

    1. 声明表里每个 `(相位, 段, 下标)` 都能取到非空 `raw`；
    2. **机械搬运性**：把源语料某条 `raw` 掺一个后缀再生成，对应用 `expected` 必须跟着变
       （若本文件里藏着抄写的字面量，这条会红）；
    3. 两份语料的 case id 各自唯一且不跨文件重复；
    4. 语料里不出现「**仅**时变段落才有的值」（`timeline` / `interval_sweep` 的值减去
       静态探针段的值）—— 同一错误串既出现在 sweep 又出现在 `calls` 时是可收的静态量；
    5. 白名单项只允许 `M4A` 一条，且必须带 `expected_diff` + `expect_prefix`
       （空放行不可接受）；
    6. **排除项的形状**：`EXCLUDED` 里的条目必须真的不可比（`raw` 为 `None` + 连接错误），
       否则「排除」就成了掩盖可用样本。
    """
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        checks.append((name, bool(ok), detail))

    phases = json.loads(src.read_text(encoding="utf-8"))
    produced = derive(src)

    for spec in CORPORA:
        for phase, section, index, case in spec.plan:
            try:
                raw = extract_section(phases, phase, section)[index]["raw"]
                ok = isinstance(raw, str) and bool(raw)
            except (RuntimeError, IndexError) as exc:
                ok, raw = False, str(exc)
            check(f"{spec.filename}/{case.id}: 能取到非空 raw", ok, str(raw)[:60])

    # 2. 机械搬运性：篡改源 raw ⇒ 生成结果必须跟着变
    mutated = json.loads(json.dumps(phases))
    phase, section, index, _case = DCP_CASES[0]
    extract_section(mutated, phase, section)[index]["raw"] = "[7, 8, 9, 124]"
    mutated_out = build_corpus(DCP, mutated)
    check("机械搬运性：源 raw 改变 ⇒ expected 跟随（本文件无抄写值）",
          mutated_out["cases"][0]["expected"] == "[7, 8, 9, 124]",
          str(mutated_out["cases"][0]["expected"]))

    # 3. id 唯一
    ids = [cid for spec in CORPORA for cid in spec.ids]
    check("case id 全局唯一（语料文件名 + id 才构成唯一键）", len(ids) == len(set(ids)),
          f"{len(ids)} vs {len(set(ids))}")

    # 4. 动态量不进语料（判据见 docstring 第 4 条）
    static: set[str] = set()
    time_varying: set[str] = set()
    for item in phases:
        if not isinstance(item, dict):
            continue
        for section in STATIC_SECTIONS:
            for row in item.get(section) or []:
                if isinstance(row, dict) and isinstance(row.get("raw"), str):
                    static.add(row["raw"])
        for section in ("timeline", "interval_sweep"):
            for row in item.get(section) or []:
                for value in (row.values() if isinstance(row, dict) else []):
                    if isinstance(value, str) and len(value) > 3:
                        time_varying.add(value)
    dynamic_only = time_varying - static
    leaked = [c["expected"] for spec in CORPORA for c in produced[spec.filename]["cases"]
              if c["expected"] in dynamic_only]
    check("语料不含随时间变化的实测值（无「仅时变段落」才有的值）", not leaked,
          "；".join(leaked[:3]))

    # 5. 白名单纪律
    whitelisted = [(spec.filename, c) for spec in CORPORA
                   for c in produced[spec.filename]["cases"] if c.get("expected_diff")]
    check("白名单项恰好 1 条且标签为 M4A",
          [c["expected_diff"] for _f, c in whitelisted] == ["M4A"],
          str([(f, c["expected_diff"]) for f, c in whitelisted]))
    check("白名单项必须带 expect_prefix（不得无条件放行）",
          all(c.get("expect_prefix") for _f, c in whitelisted),
          str([c.get("expect_prefix") for _f, c in whitelisted]))

    # 6. 排除项的形状：必须真的不可比（raw 缺失 + 连接断开）
    for phase, section, index, why in EXCLUDED:
        try:
            row = extract_section(phases, phase, section)[index]
            ok = row.get("raw") is None and "socket 关闭" in str(row.get("error"))
        except (RuntimeError, IndexError) as exc:
            ok, row = False, {"error": str(exc)}
        check(f"排除项 {phase}.{section}[{index}] 确实不可比（{why}）", ok, str(row)[:80])

    failed = [c for c in checks if not c[1]]
    log("【派生自检】")
    for name, ok, detail in checks:
        log(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  ← {detail}" if detail and not ok else ""))
    log(f"  自检 {len(checks) - len(failed)}/{len(checks)} 通过")
    return EXIT_OK if not failed else EXIT_DIFF


# --------------------------------------------------------------------------- CLI
def _render(payload: dict[str, Any]) -> str:
    """语料落盘形式：2 空格缩进 + 中文原样 + 尾部换行（与 `m2_signals.json` 同形）。"""
    return json.dumps(payload, ensure_ascii=False, indent=2) + "\n"


def main(argv: list[str] | None = None) -> int:
    """入口：自检 → 读源 → 生成 → 与仓库里的语料比对（`--check`）或落盘（`--write`）。"""
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(
        description="从 orig_responses.json 机械搬运 M4 对拍语料（m4_dcp.json / m4_empty.json）。",
        epilog="退出码：0 一致/通过；1 与仓库语料不符或自检失败；2 环境或输入异常。",
    )
    ap.add_argument("--src", default=str(here / "orig_responses.json"),
                    help="源语料（默认同目录的 orig_responses.json，= 证据文件的逐字节副本）")
    ap.add_argument("--out-dir", default=str(here), help="输出目录（默认同目录）")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="只核对，不写文件（默认）")
    mode.add_argument("--write", action="store_true", help="重新生成两份语料")
    mode.add_argument("--self-test", action="store_true", help="只跑派生性质自检（不写文件）")
    args = ap.parse_args(argv)

    src = Path(args.src)
    print("=" * 78)
    print("T-416 语料派生：orig_responses.json → m4_dcp.json / m4_empty.json（机械搬运）")
    print(f"src={src}")
    print("=" * 78)

    try:
        if args.self_test:
            return run_self_test(src)
        produced = derive(src)
    except RuntimeError as exc:
        print(f"[env] {exc}", file=sys.stderr)
        return EXIT_ENV

    out_dir = Path(args.out_dir)
    differences: list[str] = []
    for name, payload in produced.items():
        path = out_dir / name
        rendered = _render(payload)
        if args.write:
            path.write_text(rendered, encoding="utf-8", newline="\n")
            print(f"[write] {path}（{len(payload['cases'])} 个 case）")
            continue
        if not path.exists():
            differences.append(f"{name}: 仓库里不存在")
            continue
        try:
            current = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            differences.append(f"{name}: 读不出来或不是合法 JSON（{exc}）")
            continue
        if current == payload:
            print(f"[check] {name}: 与派生结果一致（{len(payload['cases'])} 个 case）")
        else:
            differences.append(f"{name}: 与派生结果不一致（请用 --write 重新生成并复核 diff）")

    if differences:
        for line in differences:
            print(f"[diff] {line}", file=sys.stderr)
        return EXIT_DIFF
    print("[exit] 0")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
