#!/usr/bin/env python
"""m3_parity_diff.py —— M3 路段/车道族 10 条命令的**黄金响应对拍**（T-307 硬验收 AC3/AC4/AC5）。

工作原理
--------
`tools/golden/m3_roads.json` 是 T-301 用原版 jar 在线实测采到的黄金语料（10 条命令 13 次请求
+ 9 条负例 + 9 条补齐探针），本工具起**本实现**的 `serve`（独立端口 7024，剔除继承的 `LS_*`
以验默认构建），按语料顺序重放同一批请求，逐项比对：

| 分类 | 含义 | 是否失败 |
|---|---|---|
| `一致` | 该项按 `kind` 判定相等（`num` 的差在容差内也算一致，并报告 delta） | 否 |
| `不一致` | 逐字/结构/集合/数值超容差 不符 | **是（退出码 1）** |
| `预期不一致` | 白名单 `EXPECTED_DIFFS` 项（原版对缺必填键直接关连接，无串可抄） | 否（逐条列出） |
| `参考` | 跨实现不可比的**动态量**（车流派生的 `vehicleNumber` 等） | 否（逐条列出） |

比较口径按 `kind`（**写死在工具的策略表里，不靠肉眼**）：

- `text` —— 逐字相等（成功串 / 错误串 / `name` / `laneNumber` / `isOpen`）；
- `json` —— 解析后**结构相等**（键集合 + 类型 + 值，键序无关）；
- `set` —— **按集合**比（Java `List.toString()` 文本、时间序列的**键集合**）；
- `num` —— 数值 + **容差** `NUM_TOLERANCE = 1e-4`（AC4 的 `laneLength` 口径）；
- `skip` —— 不收进判据，计 `参考`（车流派生的动态量）。

**为什么有 `参考` 这一桶**：黄金语料是在原版自己的车流状态下采的（`vehicleNumber`、
`vehicleAverageSpeed`、`timeEntranceVehicleCount` 的值都随该轮车辆轨迹走）。本实现的车辆
动力学与随机到达序列不同 ⇒ 这些**值**跨实现不可比；但它们的**键集合**（10 Hz 整数分桶）
是可比的强契约，故时间序列走 `set` 口径，只有标量动态量落 `参考`。
**这不是放行未定论差异**：`参考` 的每一项都逐条打印两侧取值，且 AC4/AC5 的关键量
（`laneLength`、写后回读）**都在判据内**。

**白名单纪律**：`EXPECTED_DIFFS` 只有 `D3` 一键，且只对「黄金值本身是 `None`
（原版关连接、无串可抄）」的项生效 —— 语料若把某一项写成有串的普通负例，
白名单**不会**被应用到它身上（`validate_golden` 与 `compare_case` 双重拦）。

用法
----
    python tools/m3_parity_diff.py                     # 自检 → 起服务(7024) → 对拍 → 退出码
    python tools/m3_parity_diff.py --self-test         # 只跑工具内自检（不起服务）
    python tools/m3_parity_diff.py --port 7025 --net <其它路网.xml>
    python tools/m3_parity_diff.py --attach            # 连一个已在跑的本实现（不负责起停）
    python tools/m3_parity_diff.py --orig <语料>        # 换一份黄金语料（默认 tools/golden/m3_roads.json）

退出码
------
0  全部一致（结尾打印 `ALL GREEN` 与「一致 N / 不一致 M / 预期不一致 K / 参考 R / 合计 T」）
1  存在 `不一致`
2  环境/启动失败（exe 不在、端口被占、服务未就绪、连接断开、黄金语料不可读/不完整）

日志：`runs/m3_parity_diff.log`（`runs/` 在 `.gitignore`）；服务端子进程输出写同目录
`m3_parity_diff_server.log`（不用管道：`println!` 遇 EPIPE 会 panic）。

口径说明
--------
- **预热按语料**：`meta.warmup_steps`（本语料 300 步 @ `dt=0.1` ⇒ 30 s）后开始重放，
  这样 `参考` 桶的两侧取值处在可比的仿真阶段（只是车辆状态不同，不是时间点不同）。
- **写入按语料顺序重放**：3 条写入各 2 次请求（写 → 复原），每次写入后立刻按 `after`
  的键名回读（AC5：回读值必须等于写入值，不是只对成功串）。
- **不碰** `runs/` 下的基准数据（G1 纪律），也不跑 `traj_diag`。
- **源语料只读**：本工具不写 `tools/golden/m3_roads.json`（T-301 的产物）。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, TextIO

from _spawn import no_window

__all__ = [
    "CAT_CONSISTENT",
    "CAT_MISMATCH",
    "CAT_EXPECTED",
    "CAT_REFERENCE",
    "CATEGORY_ORDER",
    "FAIL_CATEGORIES",
    "EXPECTED_DIFFS",
    "ATTR_POLICY",
    "SHAPE_ATTRS",
    "KEYSET_ATTRS",
    "COMMAND_KINDS",
    "NEGATIVE_CMDS",
    "NO_NEGATIVE_PATH",
    "DEFAULT_PORT",
    "NUM_TOLERANCE",
    "Case",
    "Golden",
    "Row",
    "ProtoSocket",
    "ParityRun",
    "compare_case",
    "compare_json_structural",
    "compare_num",
    "compare_set",
    "compare_text",
    "default_golden_path",
    "flatten_json",
    "load_golden",
    "main",
    "run_self_test",
    "validate_golden",
    "validate_shape",
]

# --------------------------------------------------------------------------- 常量
#: 服务端口。**避让 7000（原版）/ 7021（端到端）/ 7011–7014（本批冒烟）/ 7033/7034（M1/M2）**。
#: 注：`.scratch/m3-roads/issues/T-307.md` 写的是 7023，派单 prompt 改为 7024（避开并行票
#: 已占的 7011–7014 与 7023 的临近冲突），**以 prompt 为准**。
DEFAULT_PORT = 7024

#: `num` 口径的容差（AC4：`laneLength` 逐 11 条车道 `delta < 1e-4`）。
NUM_TOLERANCE = 1.0e-4

#: 训练端 roadNet 目录（黄金语料 `meta.net` 只存文件名，需在此解析成绝对路径）。
#: 与 `tools/proto_smoke.py` 的 `--net` 默认值同源（同一份路网）。
DEFAULT_NET_DIR = Path(
    r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet"
)

#: **预期不一致白名单**（`expected_diff` 标签 → 一句源码依据）。
#: 只放「原版无串可抄」的偏离；每条必须能指到源码位置。
EXPECTED_DIFFS: dict[str, str] = {
    "D3": (
        "缺必填键：原版 `ClientRequest` 取 `Object` 后直接强转，缺键在 `ClientHandler` 侧 "
        "NPE 并**关闭 socket**（T-301 实测 3 条负例 `socket_closed=true`、`raw=null`），无串可抄；"
        "本实现按 M2 裁决 D3 在参数解析层回 `请求失败：<键名>不是数字类型`（`src/road_api.rs:93-102`）"
        "或 `<前缀>：edgeId不是数字类型`（`src/lane_api.rs` 的 `int_param` 调用点），**不断连接**。"
    ),
}

CAT_CONSISTENT = "一致"
CAT_MISMATCH = "不一致"
CAT_EXPECTED = "预期不一致"
CAT_REFERENCE = "参考"

CATEGORY_ORDER: tuple[str, ...] = (CAT_CONSISTENT, CAT_MISMATCH, CAT_EXPECTED, CAT_REFERENCE)

#: 判失败的分类。**只有** `不一致` 算失败 —— `预期不一致`（白名单）与 `参考`（动态量）不算，
#: 但两者都逐条打印，不做静默放行。
FAIL_CATEGORIES: tuple[str, ...] = (CAT_MISMATCH,)

#: Java `List.toString()` 形态：`[a, b]` / `[]`（逗号**后跟一个空格**，元素无引号）。
JAVA_LIST_RE = re.compile(r"^\[(?:[^,\[\]]+(?:, [^,\[\]]+)*)?\]$")

#: 10 条命令的整条响应口径（`text` 逐字 / `set` 按集合 / `json` 摊平成逐属性比）。
COMMAND_KINDS: dict[str, str] = {
    "getEdgeIdList": "set",            # Java List 文本，顺序不可依赖（HashMap.keySet 系）
    "getLaneIdList": "set",            # 同上
    "getSingleEdgeInfo": "json",       # 单层 {attr: value}
    "getMultipleEdgesInfo": "json",    # {edge: {attr: value}}
    "getAllEdgesInfo": "json",         # {edge: {attr: value}}
    "getSingleLaneInfo": "json",       # 单层 {attr: value}
    "getAllLanesInfo": "json",         # 嵌套 {edge: {lane: {attr: value}}}
    "setLaneSpeedLimit": "text",       # 中文成功串 / 失败串
    "setLaneOpen": "text",
    "setLaneVehicleTypeRestriction": "text",
}

#: **逐属性**口径（`json` 类命令摊平后的叶子策略）。键是属性名。
#: 每个取值的依据写在这张表旁边 —— 表就是判据，不靠注释外的口头约定。
ATTR_POLICY: dict[str, str] = {
    # 静态几何/配置（与仿真状态无关）⇒ 逐字 / 数值容差
    "name": "text",                   # XML `<route name="">` ⇒ `""`（本路网全空，T-310 前后同值）
    "laneNumber": "text",             # 车道数取自路网 XML
    "laneLength": "num",              # 几何折线长（AC4 的 11 条逐条比对）
    "isOpen": "text",                 # **Integer 1/0**（不是 bool ⇒ `true` 必定判不一致）
    "speedLimit": "num",              # XML `lane.speed`（默认 30.0）
    "vehicleTypeRestriction": "json",  # `[1.0,2.0]` 形态（元素提升为 Double，O1）
    # 车流派生的动态量 ⇒ 仅记录（跨实现不可比，逐条打印两侧取值）
    "haltingNumber": "skip",
    "vehicleNumber": "skip",
    "vehicleAverageSpeed": "skip",
}

#: **密集**时间序列属性的键集合走 `set` 口径（10 Hz 整数分桶，O2）——每个 10 Hz 桶都有一项、
#: 与车流无关，故**键集合是强契约**（`temperature...` 之外的两个）。
KEYSET_ATTRS: frozenset[str] = frozenset({
    "timeVehicleAverageSpeed",
    "timeVehicleAverageAcceleration",
})

#: **稀疏**事件型时间序列属性 → 期望的**值形态**（不是键集合）。
#:
#: 与上面两个的区别是本质的：`timeEntranceVehicleCount` 只在「有车进入该路段」那一桶建键，
#: `timeExitVehicleTravelTimeList` 只在「有车驶出」那一桶建键 ⇒ **键集合就是该轮车流的函数**，
#: 与原版比必然不同（T-307 实测：黄金 8 键 / 本实现 11 键，且时间点完全不重叠）。
#: 故这两项：
#:   - 键集合 → `参考`（逐条打印两侧，不做判据）；
#:   - **值形态 → `shape` 判据**（键必须是 10 Hz 分桶文本、计数必须是整数、行程时间必须是浮点数组）
#:     这是源码契约的一部分（`EdgeStatisticsDto` 三张 `HashMap<Float,…>` + `List<Float>`），可判。
SHAPE_ATTRS: dict[str, str] = {
    "timeEntranceVehicleCount": "count_map",
    "timeExitVehicleTravelTimeList": "travel_time_map",
}

#: 每个**车道属性名**（`getAllLanesInfo` / `getSingleLaneInfo` 的合法 attributes）。
LANE_ATTRS: tuple[str, ...] = (
    "haltingNumber", "vehicleNumber", "vehicleTypeRestriction", "isOpen",
    "vehicleAverageSpeed", "laneLength", "speedLimit",
)

#: 每个**路段属性名**（`getSingleEdgeInfo` 等 3 条的合法 attributes）。
ROAD_ATTRS: tuple[str, ...] = (
    "name", "haltingNumber", "vehicleNumber", "vehicleAverageSpeed", "laneNumber",
    "timeEntranceVehicleCount", "timeExitVehicleTravelTimeList",
    "timeVehicleAverageSpeed", "timeVehicleAverageAcceleration",
)

#: 黄金语料 `negatives` 的条目**没有 `cmd` 字段**（T-301 的产物形态）⇒ 在本工具里显式登记。
#: 未登记的名字一律由 `validate_golden` 判语料缺陷（不允许静默跳过）。
NEGATIVE_CMDS: dict[str, str] = {
    "single_edge_missing_attributes": "getSingleEdgeInfo",
    "single_edge_unknown_attr": "getSingleEdgeInfo",
    "single_edge_edge99": "getSingleEdgeInfo",
    "single_lane_lane99": "getSingleLaneInfo",
    "multiple_edges_edge99": "getMultipleEdgesInfo",
    "multiple_edges_string_list": "getMultipleEdgesInfo",
    "lane_id_list_edge99": "getLaneIdList",
    "single_lane_attr_non_string": "getSingleLaneInfo",
    "set_restriction_string": "setLaneVehicleTypeRestriction",
}

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 2

#: **没有错误路径**的命令（语料里必然取不到负例，此处显式豁免而不是让它静默缺项）。
#: `getEdgeIdList`：源码 `EdgeValueRetrieval.getEdgeIdList` 不读任何参数，直接回全网段 id
#: ⇒ 无论传什么参数都成功，不存在错误串（T-301 实测也从未采到它的负例）。
NO_NEGATIVE_PATH: frozenset[str] = frozenset({"getEdgeIdList"})


# --------------------------------------------------------------------------- 数据类
@dataclass
class Case:
    """一条比对项（黄金语料的一条请求 / 负例 / 补齐探针，或一条写后回读）。"""

    id: str
    cmd: str
    params: dict[str, Any]
    expected: Any
    kind: str
    section: str = ""
    expected_diff: str = ""
    socket_closed: bool = False
    readback_attr: str = ""
    note: str = ""
    shapes: dict[str, Any] = field(default_factory=dict)


@dataclass
class Row:
    """一条对拍结果：黄金值 vs 本实现实际值 + 分类。"""

    case_id: str
    cmd: str
    kind: str
    expected: Any
    actual: Any
    category: str
    note: str = ""

    @property
    def ok(self) -> bool:
        """是否属于「不算失败」的分类（一致 / 预期不一致 / 参考）。"""
        return self.category not in FAIL_CATEGORIES


@dataclass
class Golden:
    """整份黄金语料：`meta`（路网 / 预热步数）+ 摊平后的 cases。"""

    meta: dict[str, Any]
    cases: list[Case]

    @property
    def warmup_steps(self) -> int:
        """预热步数（`meta.warmup_steps`，缺省 0）。"""
        try:
            return max(0, int(self.meta.get("warmup_steps") or 0))
        except (TypeError, ValueError):
            return 0


# --------------------------------------------------------------------------- 比较原语
def _canon(value: Any) -> str:
    """把任意值归一成可比文本（字符串原样去空白，其它用排序键的 JSON）。

    >>> _canon(1) == _canon(1.0)
    False
    """
    if isinstance(value, str):
        return value.strip()
    return json.dumps(value, ensure_ascii=False, sort_keys=True)


def _brief(value: Any, limit: int = 60) -> str:
    """把值渲染成**有界长度**的一行（失败原因里不带整棵 300 键时间序列）。

    >>> _brief("abc")
    "'abc'"
    >>> len(_brief("x" * 500)) < 80
    True
    """
    text = repr(value)
    return text if len(text) <= limit else text[: limit - 3] + "..."


def compare_text(expected: Any, actual: Any) -> tuple[bool, str]:
    """`text` 口径：两端**逐字相等**（只去行尾空白，不做子串包含）。

    `isOpen` 的 `1` vs `true` 在此必然判不一致（`_canon` 严格区分类型）。

    >>> compare_text("设置车道限速成功", "设置车道限速成功")
    (True, '')
    >>> compare_text(1, True)[0]
    False
    >>> compare_text("设置车道限速成功2", "设置车道限速成功")[0]
    False
    """
    e, a = _canon(expected), _canon(actual)
    if e == a:
        return True, ""
    return False, f"逐字不符（期望 {_brief(e)}，实际 {_brief(a)}）"


def parse_java_list(text: str) -> tuple[list[str] | None, str]:
    """把 Java `List.toString()` 文本解析成元素列表；形态不符返回 `(None, 原因)`。

    >>> parse_java_list("[1, 2]")
    (['1', '2'], '')
    >>> parse_java_list('["1", "2"]')[0] is None
    True
    """
    body = text.strip()
    if '"' in body or "'" in body:
        return None, "出现引号（Java List 文本的元素应为裸 token）"
    if not JAVA_LIST_RE.match(body):
        return None, "形态不是 Java List 文本（期望 `[a, b]`，逗号后跟一个空格）"
    inner = body[1:-1]
    if not inner:
        return [], ""
    return list(inner.split(", ")), ""


def compare_set(expected: Any, actual: Any) -> tuple[bool, str]:
    """`set` 口径：**按集合**比，形态仍须合法。

    两种输入形态都支持：Java List 文本（`[1, 2]`，先验形态再比集合）与键列表
    （时间序列的 `sorted(keys)`，直接比集合）。顺序不参与判定 —— 原版顺序来自
    `HashMap.keySet()` / `HashMap<Float,…>` 迭代，不可依赖。

    >>> compare_set("[1, 2]", "[2, 1]")
    (True, '')
    >>> compare_set("[1, 2]", '["1", "2"]')[0]
    False
    >>> compare_set(["0.1", "0.2"], ["0.2", "0.1"])
    (True, '')
    """
    if isinstance(expected, list) or isinstance(actual, list):
        if not isinstance(expected, list) or not isinstance(actual, list):
            return False, f"一端不是列表（期望 {type(expected).__name__}，实际 {type(actual).__name__}）"
        if sorted(map(str, actual)) != sorted(map(str, expected)):
            missing = sorted(set(map(str, expected)) - set(map(str, actual)))
            extra = sorted(set(map(str, actual)) - set(map(str, expected)))
            return False, f"集合不符（缺 {missing[:6]}，多 {extra[:6]}）"
        return True, ""

    exp_text, act_text = _canon(expected), _canon(actual)
    tokens, why = parse_java_list(act_text)
    if tokens is None:
        return False, f"形态不符：{why}（实际 {act_text!r}）"
    exp_tokens, why_exp = parse_java_list(exp_text)
    if exp_tokens is None:
        return False, f"黄金值形态异常（语料缺陷）：{why_exp}（{exp_text!r}）"
    if sorted(tokens) != sorted(exp_tokens):
        return False, f"集合不符（期望 {sorted(exp_tokens)}，实际 {sorted(tokens)}）"
    return True, ""


def compare_num(expected: Any, actual: Any, tol: float = NUM_TOLERANCE) -> tuple[bool, str]:
    """`num` 口径：两侧都是数值且 `|delta| <= tol`（AC4 的 `laneLength` 判据）。

    >>> compare_num(209.2325, 209.2325)
    (True, '')
    >>> compare_num(209.2325, 209.2326)[0]      # delta = 1e-4 > tol 边界
    False
    >>> compare_num("x", 1.0)[0]
    False
    """
    try:
        e, a = float(expected), float(actual)
    except (TypeError, ValueError):
        return False, f"不是数值（期望 {expected!r}，实际 {actual!r}）"
    delta = abs(e - a)
    if math.isnan(delta):
        # `NaN` / `Inf` 参与减法会得到 NaN，`NaN <= tol` 恒假 ⇒ 落到下面的「超容差」分支
        # 会给出误导性原因（"delta=nan > 1e-4"）。显式拦掉：非有限值只有**逐位相同**才算一致。
        if e == a:
            return True, ""
        return False, f"非有限值（期望 {expected!r}，实际 {actual!r}）"
    if delta <= tol:
        return True, ""
    return False, f"数值超容差（期望 {e}，实际 {a}，delta={delta:.9g} > {tol:g}）"


def _json_type_name(value: Any) -> str:
    """JSON 值的类型名（**严格区分** `int` 与 `float`，且 `bool` 不算数字）。"""
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, int):
        return "int"
    if isinstance(value, float):
        return "float"
    if isinstance(value, str):
        return "str"
    if value is None:
        return "null"
    if isinstance(value, list):
        return "array"
    if isinstance(value, dict):
        return "object"
    return type(value).__name__


def _json_diff(expected: Any, actual: Any, path: str = "$") -> list[str]:
    """递归列出两棵 JSON 树的差异（键集合 + 类型 + 值），返回人类可读的差异列表。"""
    if type(expected) is not type(actual):
        return [f"{path}: 类型 {_json_type_name(expected)} → {_json_type_name(actual)}"
                f"（{expected!r} vs {actual!r}）"]
    if isinstance(expected, dict):
        out: list[str] = []
        missing = sorted(set(expected) - set(actual))
        extra = sorted(set(actual) - set(expected))
        if missing:
            out.append(f"{path}: 缺键 {missing[:8]}")
        if extra:
            out.append(f"{path}: 多键 {extra[:8]}")
        for key in sorted(set(expected) & set(actual)):
            out.extend(_json_diff(expected[key], actual[key], f"{path}.{key}"))
        return out
    if isinstance(expected, list):
        if len(expected) != len(actual):
            return [f"{path}: 长度 {len(expected)} → {len(actual)}"]
        out = []
        for i, (e, a) in enumerate(zip(expected, actual)):
            out.extend(_json_diff(e, a, f"{path}[{i}]"))
        return out
    if expected != actual:
        return [f"{path}: 值 {_brief(expected)} → {_brief(actual)}"]
    return []


def compare_json_structural(expected: Any, actual: Any) -> tuple[bool, str]:
    """`json` 口径：解析后比**键集合 + 类型 + 值**（键序无关，`1` 与 `1.0` 不同）。

    >>> compare_json_structural("[1.0, 2.0]", [1.0, 2.0])
    (True, '')
    >>> compare_json_structural("[1, 2]", [1.0, 2.0])[0]
    False
    """
    def parse(value: Any, side: str) -> tuple[Any, str]:
        """把一侧取值解析成 JSON 树；已是 dict/list 则原样返回，解析失败给原因。"""
        if isinstance(value, (dict, list)):
            return value, ""
        if not isinstance(value, str):
            return value, ""
        try:
            return json.loads(value.strip()), ""
        except json.JSONDecodeError as exc:
            return None, f"{side}不是合法 JSON（{exc}）：{value[:80]!r}"

    exp, err_e = parse(expected, "黄金值")
    if err_e:
        return False, err_e
    act, err_a = parse(actual, "实际值")
    if err_a:
        return False, err_a
    diffs = _json_diff(exp, act)
    if diffs:
        return False, "；".join(diffs[:6]) + ("…" if len(diffs) > 6 else "")
    return True, ""


# --------------------------------------------------------------------------- 摊平
def _leaf_name(path: str) -> str:
    """点路径的最后一段（`$.1.name` → `name`）。"""
    return path.rsplit(".", 1)[-1]


def _policy_for(path: str) -> str:
    """叶子路径 → 口径（未登记的属性按 `text` 从严比，语料侧由 `validate_golden` 拦住）。"""
    return ATTR_POLICY.get(_leaf_name(path), "text")


def flatten_json(path: str, expected: Any, actual: Any,
                 out: list[tuple[str, str, Any, Any]]) -> None:
    """把两棵 JSON 树摊平成 `(path, kind, expected, actual)` 项列表。

    - **对象**：先出一条 `set` 项比键集合，再逐键递归；
    - **密集时间序列**（`KEYSET_ATTRS`）：整体出一条 `set` 项比**键集合**，不进值；
    - **稀疏事件序列**（`SHAPE_ATTRS`）：键集合落 `skip`（车流函数），**值形态**落 `shape` 判据；
    - **数组**：一条 `json` 项做结构相等（`vehicleTypeRestriction` 走这里）；
    - **标量**：按 `ATTR_POLICY` 出项。
    """
    leaf = _leaf_name(path) if path != "$" else ""
    if isinstance(expected, dict) and path != "$" and leaf in SHAPE_ATTRS:
        out.append((f"{path}{{keys}}", "skip", sorted(expected),
                    sorted(actual) if isinstance(actual, dict) else None))
        out.append((path, "shape", SHAPE_ATTRS[leaf], actual))
        return
    if isinstance(expected, dict):
        if path != "$" and leaf in KEYSET_ATTRS:
            exp_keys = sorted(expected)
            act_keys = sorted(actual) if isinstance(actual, dict) else []
            out.append((f"{path}{{keys}}", "set", exp_keys, act_keys))
            return
        out.append((path, "set", sorted(expected),
                    sorted(actual) if isinstance(actual, dict) else None))
        if not isinstance(actual, dict):
            return
        for key in sorted(expected):
            flatten_json(f"{path}.{key}", expected[key], actual.get(key), out)
        return
    if isinstance(expected, list):
        out.append((path, "json", expected, actual))
        return
    out.append((path, _policy_for(path), expected, actual))


#: 10 Hz 分桶键的文本形态（`roundFloat(bucket/10.0, 1)` ⇒ `"3.6"` / `"30.0"`）。
BUCKET_KEY_RE = re.compile(r"^\d+\.\d$")


def validate_shape(shape: str, actual: Any) -> tuple[bool, str]:
    """`shape` 口径：按属性名校验**值形态**（不看具体数值，故跨实现可比）。

    | shape | 要求 |
    |---|---|
    | `count_map` | 对象；键是 10 Hz 分桶文本；值是**整数**（`Integer` 计数） |
    | `travel_time_map` | 对象；键是 10 Hz 分桶文本；值是**浮点数组** |

    依据：`EdgeStatisticsDto.java:8-11` 的 `HashMap<Float,…>` + `timeExitVehicleTravelTimeList`
    是 `HashMap<Float, List<Float>>`（T-301 O2 实测键为 `0.1…30.0` 的 10 Hz 浮点）。

    >>> validate_shape("count_map", {"0.1": 1, "0.2": 2})
    (True, '')
    >>> validate_shape("count_map", {"0.1": "1"})[0]
    False
    >>> validate_shape("travel_time_map", {"1.5": [7.3]})
    (True, '')
    >>> validate_shape("travel_time_map", {"1.5": 7.3})[0]
    False
    """
    if shape not in ("count_map", "travel_time_map"):
        return False, f"未知 shape {shape!r}（策略表缺陷）"
    if not isinstance(actual, dict):
        return False, f"不是 JSON 对象（{type(actual).__name__}）"
    for key, value in actual.items():
        if not BUCKET_KEY_RE.match(str(key)):
            return False, f"键 {key!r} 不是 10 Hz 分桶文本"
        if shape == "count_map":
            if isinstance(value, bool) or not isinstance(value, int):
                return False, f"键 {key} 的值不是整数（{_brief(value)}，应为 Integer 计数）"
        else:  # travel_time_map
            if not isinstance(value, list):
                return False, f"键 {key} 的值不是数组（{_brief(value)}，应为 List<Float>）"
            for item in value:
                if isinstance(item, bool) or not isinstance(item, (int, float)):
                    return False, f"键 {key} 的数组元素不是数值（{_brief(item)}）"
    return True, ""


def _compare_item(case_id: str, cmd: str, path: str, kind: str,
                  expected: Any, actual: Any) -> Row:
    """按 `kind` 判一条摊平项（`set` 的键项、`num`、`json`、`text`、`skip`）。"""
    label = f"{case_id}{path[1:]}" if path != "$" else case_id
    if kind == "skip":
        return Row(label, cmd, kind, expected, actual, CAT_REFERENCE,
                   "动态量（车流派生），跨实现不可比")
    comparator = {
        "text": compare_text,
        "set": compare_set,
        "num": compare_num,
        "json": compare_json_structural,
        "shape": validate_shape,
    }.get(kind)
    if comparator is None:
        return Row(label, cmd, kind, expected, actual, CAT_MISMATCH,
                   f"未知 kind {kind!r}（策略表缺陷）")
    ok, why = comparator(expected, actual)
    if ok:
        extra = ""
        if kind == "num":
            try:
                extra = f"delta={abs(float(expected) - float(actual)):.9g}"
            except (TypeError, ValueError):
                extra = ""
        return Row(label, cmd, kind, expected, actual, CAT_CONSISTENT, extra)
    return Row(label, cmd, kind, expected, actual, CAT_MISMATCH, why)


def _parse_actual(text: str) -> tuple[Any, str]:
    """把本实现的响应解析成 JSON 树（失败给原因，供 `json` 类命令报不一致）。"""
    try:
        return json.loads(text), ""
    except json.JSONDecodeError as exc:
        return None, f"本实现响应不是合法 JSON（{exc}）：{text[:120]!r}"


def compare_case(case: Case, actual: str) -> list[Row]:
    """按 `case.kind` 把一条 case 判成若干 [`Row`]（`json` 类会摊平成多条）。

    白名单只在**黄金值本身无串可抄**（`socket_closed and expected is None`）时生效，
    这样白名单只能放行「原版关连接」那一类偏离，吞不掉任何普通差异。
    """
    if case.expected_diff:
        reason = EXPECTED_DIFFS.get(case.expected_diff)
        if reason is None:
            return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH,
                        f"白名单标签 {case.expected_diff!r} 未在 EXPECTED_DIFFS 登记")]
        if not (case.socket_closed and case.expected is None):
            return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH,
                        f"{case.expected_diff} 只能用在「原版关连接、无串可抄」的项上"
                        f"（本条 socket_closed={case.socket_closed} expected={case.expected!r}）")]
        if not actual.strip():
            return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH,
                        f"{case.expected_diff}：本实现也未回任何串（契约要求回错误串且不断连接）")]
        return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_EXPECTED, reason)]

    if case.kind == "json":
        parsed, err = _parse_actual(actual)
        if err:
            return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH, err)]
        # 黄金值在语料里是**原始 JSON 文本**（原版逐字响应），必须解析成树才能摊平；
        # 直接把字符串喂给 `flatten_json` 会被当成标量 ⇒ 整条退化成 `text` 逐字比（首版 bug）。
        expected_tree = case.shapes.get("parsed")
        if expected_tree is None:
            try:
                expected_tree = json.loads(case.expected)
            except json.JSONDecodeError as exc:
                return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH,
                            f"黄金值不是合法 JSON（语料缺陷）：{exc}")]
        items: list[tuple[str, str, Any, Any]] = []
        flatten_json("$", expected_tree, parsed, items)
        return [_compare_item(case.id, case.cmd, p, k, e, a) for p, k, e, a in items]

    if case.kind == "set":
        ok, why = compare_set(case.expected, actual)
        return [Row(case.id, case.cmd, case.kind, case.expected, actual,
                    CAT_CONSISTENT if ok else CAT_MISMATCH, "" if ok else why)]

    if case.kind != "text":
        # 未知 kind **不得**落到 `text` 兜底：那会让一条策略表缺陷（例如把 `num` 拼错成
        # `nm`）静默降级成逐字比，值恰好相同的项就变成假绿。故显式判不一致。
        return [Row(case.id, case.cmd, case.kind, case.expected, actual, CAT_MISMATCH,
                    f"未知 kind {case.kind!r}（策略表缺陷，不得按 text 兜底）")]

    ok, why = compare_text(case.expected, actual)
    return [Row(case.id, case.cmd, case.kind, case.expected, actual,
                CAT_CONSISTENT if ok else CAT_MISMATCH, "" if ok else why)]


# --------------------------------------------------------------------------- 黄金语料
def _repo_root() -> Path:
    """仓库根（`tools/` 的上一级）：默认 exe / 语料 / 日志都相对它解析。"""
    return Path(__file__).resolve().parents[1]


def default_golden_path() -> Path:
    """默认黄金语料路径：`<repo>/tools/golden/m3_roads.json`（版本控制内，不读 `runs/`）。"""
    return _repo_root() / "tools" / "golden" / "m3_roads.json"


def resolve_net(raw: Any, cli_net: str) -> Path:
    """把语料 `meta.net` 解析成绝对路径（语料只存文件名，如 `ramp_merge_2_zadao_highM.xml`）。

    CLI `--net` 优先；否则依次试「语料原文（绝对路径）」「`DEFAULT_NET_DIR` 下的同名文件」。
    """
    if cli_net:
        return Path(cli_net)
    text = str(raw or "")
    if not text:
        return Path("")
    candidate = Path(text)
    if candidate.is_absolute():
        return candidate
    return DEFAULT_NET_DIR / candidate.name


def _write_readback_case(section: str, cmd: str, index: int, params: dict[str, Any],
                         after: dict[str, Any]) -> Case | None:
    """把写入语料的 `after` 键（`getSingleLaneInfo.speedLimit`）折成一条回读 case（AC5）。

    `after` 的键形如 `<命令>.<属性>`，值是该次回读的**原始 JSON 文本**；回读请求用写入
    同一 `edgeId`/`laneId` + 单个属性名（这样响应只有一个键，逐字比才稳定）。
    """
    if not after:
        return None
    (key, raw_expected), = after.items()
    read_cmd, _, attr = key.partition(".")
    if not attr:
        return None
    readback_params = {
        "edgeId": params.get("edgeId"),
        "laneId": params.get("laneId"),
        "attributes": [attr],
    }
    return Case(
        id=f"{section}[{index}].after", cmd=read_cmd, params=readback_params,
        expected=raw_expected, kind="text", section=section, readback_attr=attr,
        note=f"{cmd} 写后回读 {attr}",
    )


def _cases_from_commands(section: str, spec: dict[str, Any]) -> list[Case]:
    """把 `commands.<cmd>` 的每个 request 折成一条 case（写入再补一条回读 case）。"""
    out: list[Case] = []
    kind = COMMAND_KINDS[section]
    for index, request in enumerate(spec.get("requests") or []):
        params = request.get("params") or {}
        raw = request.get("raw")
        out.append(Case(
            id=f"{section}[{index}]", cmd=section, params=params, expected=raw,
            kind=kind, section=section,
            note=str(request.get("note") or ""),
        ))
        readback = _write_readback_case(section, section, index, params,
                                        request.get("after") or {})
        if readback is not None:
            out.append(readback)
    return out


def load_golden(path: Path) -> Golden:
    """读黄金语料并摊平成 cases；结构异常抛 `RuntimeError`（由 `main` 折成退出码 2）。"""
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise RuntimeError(f"读不到黄金语料 {path}：{exc}") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"黄金语料不是合法 JSON：{path}（{exc}）") from exc
    if not isinstance(raw, dict) or not isinstance(raw.get("commands"), dict):
        raise RuntimeError(f"黄金语料结构异常（缺 commands 对象）：{path}")

    cases: list[Case] = []
    for cmd, spec in raw["commands"].items():
        if cmd not in COMMAND_KINDS:
            raise RuntimeError(f"黄金语料含非本族命令 {cmd!r}（{path}）")
        cases.extend(_cases_from_commands(cmd, spec))

    for name, neg in (raw.get("negatives") or {}).items():
        cmd = NEGATIVE_CMDS.get(name)
        if cmd is None:
            raise RuntimeError(f"负例 {name!r} 未在 NEGATIVE_CMDS 登记（{path}）")
        closed = bool(neg.get("socket_closed"))
        expected = neg.get("raw")
        cases.append(Case(
            id=f"negatives.{name}", cmd=cmd, params=neg.get("params") or {},
            expected=expected, kind="text", section="negatives",
            expected_diff="D3" if (closed and expected is None) else "",
            socket_closed=closed, note=str(neg.get("note") or ""),
        ))

    for name, probe in (raw.get("extra_probes") or {}).items():
        cmd = str(probe.get("cmd") or "")
        if cmd not in COMMAND_KINDS:
            raise RuntimeError(f"补齐探针 {name!r} 的 cmd={cmd!r} 不在本族命令表内（{path}）")
        cases.append(Case(
            id=f"extra.{name}", cmd=cmd, params=probe.get("params") or {},
            expected=probe.get("raw"), kind="text", section="extra_probes",
            socket_closed=bool(probe.get("socket_closed")),
            note=str(probe.get("reason") or ""),
        ))

    # 「json」类命令的期望值必须是形态正确的对象：否则是语料缺陷，早失败而不是对拍中途崩
    for case in cases:
        if case.kind == "json":
            if not isinstance(case.expected, str):
                raise RuntimeError(f"{case.id}: json 类期望值不是字符串（{path}）")
            try:
                case.shapes = {"parsed": json.loads(case.expected)}
            except json.JSONDecodeError as exc:
                raise RuntimeError(f"{case.id}: 期望值不是合法 JSON（{exc}，{path}）") from exc

    if not cases:
        raise RuntimeError(f"黄金语料为空：{path}")
    return Golden(meta=raw, cases=cases)


def validate_golden(golden: Golden) -> list[str]:
    """语料完整性校验（**纯静态**，不起服务也能跑）；返回问题清单（空 = 通过）。

    校验的是「这份语料够不够支撑 AC3/AC4/AC5」：10 条命令各 ≥1 项、3 条写入各含
    写后回读、`laneLength` 覆盖 11 条车道、属性口径全登记、白名单项形态正确。
    """
    problems: list[str] = []

    seen = {case.section for case in golden.cases}
    for cmd in COMMAND_KINDS:
        if cmd not in seen:
            problems.append(f"命令 {cmd} 在语料中无任何比对项")
    unknown_sections = sorted(seen - set(COMMAND_KINDS) - {"negatives", "extra_probes"})
    if unknown_sections:
        problems.append(f"语料含未登记 section：{unknown_sections}")

    # 3 条写入：每条 ≥2 次请求（写 + 复原）且每次带 `after` 回读
    for cmd in ("setLaneSpeedLimit", "setLaneOpen", "setLaneVehicleTypeRestriction"):
        writes = [c for c in golden.cases if c.section == cmd and not c.readback_attr]
        readbacks = [c for c in golden.cases if c.section == cmd and c.readback_attr]
        if len(writes) < 2:
            problems.append(f"{cmd} 的写入请求仅 {len(writes)} 次 < 2（缺「写 + 复原」）")
        if not readbacks:
            problems.append(f"{cmd} 缺写后回读项（AC5）")
        if len(readbacks) != len(writes):
            problems.append(
                f"{cmd} 写入 {len(writes)} 次但回读仅 {len(readbacks)} 次（AC5 要求逐次回读）")

    # 负例覆盖率：每条命令至少 1 项错误串（`getEdgeIdList` 无参数、源码里没有错误路径
    # ——`EdgeValueRetrieval` 对空参直接回全集，故豁免，见 `NO_NEGATIVE_PATH`）。
    neg_cmds = {c.cmd for c in golden.cases if c.section in ("negatives", "extra_probes")}
    for cmd in COMMAND_KINDS:
        if cmd in NO_NEGATIVE_PATH or cmd in neg_cmds:
            continue
        problems.append(f"命令 {cmd} 无任何负例/错误串项")

    # AC4：`getAllLanesInfo` 的 `laneLength` 必须覆盖 11 条车道（**从期望值树里数**，
    # 因为 `laneLength` 项不在 `Golden.cases` 上，而是摊平 `json` 类 case 之后才出现）
    lane_lengths = 0
    for case in golden.cases:
        if case.section != "getAllLanesInfo" or not case.shapes:
            continue
        items: list[tuple[str, str, Any, Any]] = []
        flatten_json("$", case.shapes["parsed"], case.shapes["parsed"], items)
        lane_lengths += sum(1 for p, k, _, _ in items
                            if k == "num" and p.endswith(".laneLength"))
    if lane_lengths != 11:
        problems.append(f"getAllLanesInfo 的 laneLength 项 {lane_lengths} 条 != 11（AC4）")

    # 属性口径必须全部登记（否则摊平后会有一批条目按兜底 text 静默从严/从宽比）
    for case in golden.cases:
        if case.kind != "json" or not case.shapes:
            continue
        for attr in _iter_attr_names(case.shapes["parsed"]):
            if attr in KEYSET_ATTRS or attr in SHAPE_ATTRS:
                continue
            if attr not in ATTR_POLICY:
                problems.append(f"{case.id}: 属性 {attr!r} 未在 ATTR_POLICY 登记")

    # 时间序列三类属性都必须被语料实际覆盖（否则「键集合 / 值形态」判据形同虚设）
    seen_attrs: set[str] = set()
    for case in golden.cases:
        if case.kind == "json" and case.shapes:
            seen_attrs.update(_iter_attr_names(case.shapes["parsed"]))
    for attr in list(KEYSET_ATTRS) + list(SHAPE_ATTRS):
        if attr not in seen_attrs:
            problems.append(f"时间序列属性 {attr!r} 未被任何 json 类 case 覆盖")

    # 白名单项形态：必须「原版关连接 + 无串」
    for case in golden.cases:
        if case.expected_diff and not (case.socket_closed and case.expected is None):
            problems.append(f"{case.id}: expected_diff 用在有串的项上（白名单不得走私）")
        if case.section == "negatives" and case.socket_closed and case.expected is not None:
            problems.append(f"{case.id}: 语料自称关连接但给了串（自相矛盾）")

    # 本族命令集合（防止语料把 M1/M2 的命令混进来）
    extra_cmds = sorted({c.cmd for c in golden.cases} - set(COMMAND_KINDS))
    if extra_cmds:
        problems.append(f"语料含非本族命令：{extra_cmds}")

    return problems


def _iter_attr_names(obj: Any) -> Iterable[str]:
    """遍历 JSON 树里出现过的**叶子属性名**（跳过时间序列内部的浮点键）。"""
    if isinstance(obj, dict):
        for key, value in obj.items():
            if key in KEYSET_ATTRS or key in SHAPE_ATTRS:
                yield key
                continue
            narrow = str(key).replace(".", "")
            if narrow.isdigit():
                yield from _iter_attr_names(value)
                continue
            yield key
            yield from _iter_attr_names(value)


# --------------------------------------------------------------------------- 自检
def run_self_test(golden: Golden | None = None, log: Any = print) -> int:
    """工具内自检：比较原语的可失败性 + 语料完整性（AC3/AC4/AC5 的工具内锚点）。

    每条自检都是**会失败**的断言（不是恒真式）：期望值取自 Java 语义与 AC 原文，
    不是「拿实现重算一遍」。

    返回 0 = 全通过；1 = 有自检失败。
    """
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        """登记一条自检结果（`detail` 仅在该条失败时打印）。"""
        checks.append((name, bool(ok), detail))

    # --- text 口径：逐字，不用子串 ---
    check("text/同串判一致", compare_text("设置车道限速成功", "设置车道限速成功")[0])
    check("text/尾加字符判不一致（可失败性）",
          not compare_text("设置车道限速成功2", "设置车道限速成功")[0])
    check("text/前缀相同不算一致（不用子串代替）",
          not compare_text("设置车道限速成功", "设置车道限速成功（已忽略）")[0])
    check("text/isOpen 的 1 → true 判不一致（AC6 的灵敏度判据）",
          not compare_text(1, True)[0])
    check("text/isOpen 的 0 → false 判不一致", not compare_text(0, False)[0])
    check("text/浮点 30.0 与整数 30 判不一致（类型严格）",
          not compare_text(30.0, 30)[0])

    # --- set 口径 ---
    check("set/Java List 换序仍判一致", compare_set("[1, 2]", "[2, 1]")[0])
    check("set/Java List 含引号判不一致", not compare_set("[1, 2]", '["1", "2"]')[0])
    check("set/Java List 缺空格判不一致（形态）", not compare_set("[1, 2]", "[1,2]")[0])
    check("set/单边缺失判不一致", not compare_set("[1, 2, 3]", "[1, 2]")[0])
    check("set/时间序列键集合换序仍判一致",
          compare_set(["0.1", "0.2", "0.3"], ["0.3", "0.1", "0.2"])[0])
    check("set/时间序列少一个键判不一致（O2 的 10 Hz 分桶判据）",
          not compare_set(["0.1", "0.2"], ["0.1", "0.2", "0.3"])[0])

    # --- num 口径（AC4） ---
    check("num/等值判一致", compare_num(209.2325, 209.2325)[0])
    check("num/delta=5e-5 在容差内判一致", compare_num(209.2325, 209.23255)[0])
    check("num/delta=2e-4 超容差判不一致（AC4 的 1e-4 边界）",
          not compare_num(209.2325, 209.2327)[0])
    check("num/非数值判不一致", not compare_num("x", 1.0)[0])
    # 回归断言（T-307 Falsify ①）：`NaN` 参与减法得 NaN，`NaN <= tol` 恒假，首版会落到
    # 「超容差」分支并打出误导性的 `delta=nan > 1e-4`。非有限值必须走独立分支。
    check("num/非有限值给出「非有限值」原因而不是「超容差」",
          not compare_num(float("nan"), 1.0)[0]
          and "非有限值" in compare_num(float("nan"), 1.0)[1],
          compare_num(float("nan"), 1.0)[1])
    check("num/同号 inf 逐位相同判一致", compare_num(float("inf"), float("inf"))[0])

    # --- json 口径 ---
    check("json/[1.0,2.0] 结构相等判一致",
          compare_json_structural("[1.0,2.0]", [1.0, 2.0])[0])
    check("json/[1,2] 与 [1.0,2.0] 判不一致（元素提升是契约，O1）",
          not compare_json_structural("[1, 2]", [1.0, 2.0])[0])
    check("json/键序无关判一致",
          compare_json_structural('{"a":1,"b":2}', {"b": 2, "a": 1})[0])

    # --- shape 口径：稀疏事件序列只判值形态（键集合是车流函数，不可跨实现比） ---
    check("shape/count_map 合法形态判一致",
          validate_shape("count_map", {"0.1": 1, "30.0": 2})[0])
    check("shape/count_map 空表合法（该轮无车进入）", validate_shape("count_map", {})[0])
    check("shape/count_map 整秒键判不一致（须 10 Hz 分桶）",
          not validate_shape("count_map", {"1": 1})[0])
    check("shape/count_map 值非整数判不一致（Integer 契约）",
          not validate_shape("count_map", {"0.1": 1.0})[0])
    check("shape/count_map 值 bool 判不一致（bool 不算整数）",
          not validate_shape("count_map", {"0.1": True})[0])
    check("shape/travel_time_map 合法形态判一致",
          validate_shape("travel_time_map", {"1.5": [7.3, 6.8]})[0])
    check("shape/travel_time_map 值非数组判不一致（List<Float> 契约）",
          not validate_shape("travel_time_map", {"1.5": 7.3})[0])
    check("shape/travel_time_map 数组元素非数值判不一致",
          not validate_shape("travel_time_map", {"1.5": ["x"]})[0])
    check("shape/未知 shape 判不一致（策略表缺陷不得静默通过）",
          not validate_shape("bogus", {})[0])

    # --- 摊平：密集时间序列比键集合、稀疏事件序列判形态、标量按策略 ---
    exp = {"1": {"vehicleNumber": 2, "laneLength": 209.2325, "name": "",
                 "timeVehicleAverageSpeed": {"0.1": 0.0, "0.2": 0.0},
                 "timeEntranceVehicleCount": {"9.0": 1},
                 "timeExitVehicleTravelTimeList": {"18.4": [8.4]}}}
    act = {"1": {"vehicleNumber": 7, "laneLength": 209.2325, "name": "",
                 "timeVehicleAverageSpeed": {"0.2": 0.0, "0.1": 0.0},
                 # 稀疏事件序列：本实现键集合与黄金不同（车流函数）⇒ 键落参考、值形态仍判
                 "timeEntranceVehicleCount": {"3.0": 1, "6.0": 2},
                 "timeExitVehicleTravelTimeList": {"10.3": [7.3]}}}
    items: list[tuple[str, str, Any, Any]] = []
    flatten_json("$", exp, act, items)
    kinds = {p: k for p, k, _, _ in items}
    check("摊平/密集时间序列出集合项且不进值",
          kinds.get("$.1.timeVehicleAverageSpeed{keys}") == "set")
    check("摊平/稀疏序列键集合落 skip（车流函数）",
          kinds.get("$.1.timeEntranceVehicleCount{keys}") == "skip")
    check("摊平/稀疏序列值形态落 shape 判据",
          kinds.get("$.1.timeEntranceVehicleCount") == "shape")
    check("摊平/动态量按 skip（vehicleNumber）", kinds.get("$.1.vehicleNumber") == "skip")
    check("摊平/laneLength 按 num", kinds.get("$.1.laneLength") == "num")
    check("摊平/name 按 text", kinds.get("$.1.name") == "text")
    rows = [_compare_item("c", "getAllLanesInfo", p, k, e, a) for p, k, e, a in items]
    check("摊平/动态量与稀疏键集合落 `参考` 而非失败",
          all(r.category == CAT_REFERENCE for r in rows if r.kind == "skip"))
    check("摊平/静态量与值形态落 `一致`",
          all(r.category == CAT_CONSISTENT
              for r in rows if r.kind in ("num", "text", "set", "json", "shape")))

    # --- 白名单纪律：只有 D3，且只对「原版关连接、无串可抄」生效 ---
    check("白名单只含 D3 一键", set(EXPECTED_DIFFS) == {"D3"}, f"实际 {sorted(EXPECTED_DIFFS)}")
    d3 = Case(id="d3", cmd="getSingleEdgeInfo", params={}, expected=None, kind="text",
              expected_diff="D3", socket_closed=True)
    check("D3 在「golden 无串 + 本实现回串」时判预期不一致",
          compare_case(d3, "请求失败：edgeId不是数字类型")[0].category == CAT_EXPECTED)
    check("D3 在本实现也不回串时判不一致（不得静默放行）",
          compare_case(d3, "")[0].category == CAT_MISMATCH)
    smuggled = Case(id="s", cmd="getSingleEdgeInfo", params={}, expected="甲", kind="text",
                    expected_diff="D3", socket_closed=True)
    check("D3 用在有串的黄金项上判不一致（白名单不吞普通差异）",
          compare_case(smuggled, "乙")[0].category == CAT_MISMATCH)
    unknown_tag = Case(id="u", cmd="getSingleEdgeInfo", params={}, expected=None, kind="text",
                       expected_diff="D9", socket_closed=True)
    check("未登记的白名单标签判不一致",
          compare_case(unknown_tag, "任意")[0].category == CAT_MISMATCH)

    # --- 回归断言：json 类响应不是 JSON 时必须判不一致（不能当 0 条比对放行） ---
    bad = Case(id="bad", cmd="getSingleEdgeInfo", params={}, expected='{"name":""}', kind="json")
    bad_rows = compare_case(bad, "获取路段信息失败：路段99不存在")
    check("json 类响应非 JSON 判不一致（不得当 0 条放行）",
          len(bad_rows) == 1 and bad_rows[0].category == CAT_MISMATCH,
          f"{[(r.case_id, r.category) for r in bad_rows]}")

    # 回归断言（T-307 Falsify ②）：未知 kind **不得**落到 `text` 兜底。
    # 首版用一个 `except` 式兜底，把 `num` 拼错成 `nm` 时该条会静默变成逐字比 ——
    # 期望值与实际值恰好字面相同的项就成了假绿（覆盖率达标但零灵敏度）。
    typo = Case(id="typo", cmd="getAllLanesInfo", params={}, expected="209.2325", kind="nm")
    typo_rows = compare_case(typo, "209.2325")
    check("未知 kind 判不一致（不得按 text 兜底静默放行）",
          typo_rows[0].category == CAT_MISMATCH and "未知 kind" in typo_rows[0].note,
          f"{[(r.category, r.note[:40]) for r in typo_rows]}")

    # --- 语料完整性 ---
    if golden is not None:
        problems = validate_golden(golden)
        check("黄金语料完整性校验通过（AC3/AC4/AC5 前提）", not problems,
              "；".join(problems[:6]))

    failed = [c for c in checks if not c[1]]
    log("【工具内自检】")
    for name, ok_, detail in checks:
        flag = "PASS" if ok_ else "FAIL"
        log(f"  {flag}  {name}" + (f"  ← {detail}" if detail and not ok_ else ""))
    log(f"  自检 {len(checks) - len(failed)}/{len(checks)} 通过")
    return EXIT_OK if not failed else EXIT_FAILED


# --------------------------------------------------------------------------- 服务端
class ProtoSocket:
    """一请求一响应文本客户端（单行 JSON + `\\n` 分帧，按需累积到换行）。"""

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT,
                 timeout: float = 120.0) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = b""

    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令并返回响应文本（已去掉行尾换行）。"""
        msg = json.dumps({
            "clientRequestFunction": function,
            "clientRequestParameter": params or {},
        }, ensure_ascii=False) + "\n"
        self._sock.sendall(msg.encode("utf-8"))
        while b"\n" not in self._buf:
            chunk = self._sock.recv(1 << 20)
            if not chunk:
                raise ConnectionError(f"服务端关闭连接（等待 {function} 的响应时）")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip()

    def close(self) -> None:
        """关闭连接。"""
        self._sock.close()


def _clean_env() -> dict[str, str]:
    """剔除全部 `LS_*` 的环境变量副本（验的是默认构建行为）。"""
    return {k: v for k, v in os.environ.items() if not k.startswith("LS_")}


def _port_report(port: int) -> list[str]:
    """`netstat -ano` 里「本端口仍在本地地址列被占用」的行（`TIME_WAIT` 不计占用）。"""
    try:
        out = subprocess.run(["netstat", "-ano"], capture_output=True, text=True,
                             timeout=60, **no_window()).stdout
    except (OSError, subprocess.SubprocessError) as exc:
        return [f"netstat 执行失败: {exc}"]
    hits: list[str] = []
    any_re = re.compile(rf":{port}(?:\s|$)")
    for raw in out.splitlines():
        line = raw.strip()
        if not any_re.search(line):
            continue
        fields = line.split()
        if len(fields) >= 2 and fields[1].endswith(f":{port}") and "TIME_WAIT" not in line:
            hits.append(line)
    return hits


def _wait_port_free(port: int, timeout: float = 10.0) -> tuple[bool, list[str]]:
    """轮询直到本端口不再被占用（返回 `(是否释放, 占用行)`）。"""
    deadline = time.time() + timeout
    hits: list[str] = []
    while True:
        hits = _port_report(port)
        if not hits:
            return True, []
        if time.time() >= deadline:
            return False, hits
        time.sleep(0.25)


def _kill_tree(pid: int) -> None:
    """按 PID 树强制结束服务进程（`taskkill /F /T /PID`）。"""
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)], capture_output=True, text=True,
                   **no_window())


def _start_server(exe: Path, net: Path, port: int, dt: float,
                  sink: TextIO) -> subprocess.Popen[str]:
    """起 `liikesim-rs serve`，输出写到 `sink`（文件句柄），并剔除继承的 `LS_*`。"""
    cmd = [str(exe), "serve", "--net", str(net), "--dt", str(dt), "--port", str(port)]
    return subprocess.Popen(cmd, stdout=sink, stderr=subprocess.STDOUT, env=_clean_env(),
                            **no_window())


def _connect(port: int, timeout: float = 25.0) -> ProtoSocket:
    """等服务起来并连上。"""
    deadline = time.time() + timeout
    last: Exception | None = None
    while time.time() < deadline:
        try:
            return ProtoSocket(port=port)
        except OSError as exc:
            last = exc
            time.sleep(0.2)
    raise RuntimeError(f"连不上 127.0.0.1:{port}（{last}）")


# --------------------------------------------------------------------------- 执行器
class ParityRun:
    """逐 case 重放并记账（观测 → 摊平 → 比对）。"""

    def __init__(self, client: ProtoSocket, golden: Golden, log_path: Path,
                 quiet: bool = False) -> None:
        self._c = client
        self._golden = golden
        self.log_path = log_path
        self.rows: list[Row] = []
        self.lines: list[str] = []
        #: 自检用的替身 run 不打印（否则探针行会混进真实报告，读起来像真的 FAIL）
        self._quiet = quiet

    def note(self, line: str = "") -> None:
        """打印并缓存一行输出（缓存用于一次性落日志；`quiet` 模式只缓存不打印）。"""
        if not self._quiet:
            print(line, flush=True)
        self.lines.append(line)

    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令（不记账）。"""
        return self._c.call(function, params or {})

    def prepare(self, warmup_steps: int) -> str:
        """起仿真 + 按语料预热 `warmup_steps` 步（使 `参考` 桶两侧处于可比阶段）。"""
        t = self.call("getSimulationTime")
        try:
            float(t)
        except ValueError:
            raise RuntimeError(f"服务未就绪：getSimulationTime 返回 {t!r}（应为 Float 文本）")
        self.note(f"[fixture] getSimulationTime -> {t}（就绪）")
        resp = self.call("start")
        self.note(f"[fixture] start -> {resp}")
        if "成功" not in resp:
            raise RuntimeError(f"start 未成功：{resp!r}")
        for i in range(warmup_steps):
            self.call("simulationStep")
            if warmup_steps >= 50 and (i + 1) % 50 == 0:
                self.note(f"[fixture] 预热 {i + 1}/{warmup_steps} 步")
        if warmup_steps:
            self.note(f"[fixture] 预热完成：{warmup_steps} 步 ⇒ "
                      f"getSimulationTime -> {self.call('getSimulationTime')}")
        return resp

    def run_case(self, case: Case) -> list[Row]:
        """发一条 case 的观测命令 → 按 `kind` 摊平比对 → 记账。

        连接断开一律计 `不一致`：本实现的契约是**永不主动关连接**（M2 裁决 D3），
        黄金值那边永远是一条文本，不是 EOF。
        """
        try:
            actual = self.call(case.cmd, case.params)
        except ConnectionError as exc:
            row = Row(case.id, case.cmd, case.kind, case.expected, "",
                      CAT_MISMATCH, f"服务端关闭了连接（本实现契约要求不断连接）：{exc}")
            self.rows.append(row)
            self.note(f"  FAIL  {case.id:<40} {case.cmd:<32} 连接断开：{exc}")
            return [row]

        rows = compare_case(case, actual)
        self.rows.extend(rows)
        bad = [r for r in rows if not r.ok]
        refer = [r for r in rows if r.category == CAT_REFERENCE]
        expd = [r for r in rows if r.category == CAT_EXPECTED]
        if bad:
            flag = "FAIL"
        elif expd:
            flag = "EXPD"
        elif refer and len(refer) == len(rows):
            flag = "REF"
        else:
            flag = "PASS"
        summary = f"{len(rows)} 项：一致 {len(rows) - len(bad) - len(refer) - len(expd)}"
        if expd:
            summary += f" / 预期不一致 {len(expd)}"
        if refer:
            summary += f" / 参考 {len(refer)}"
        if bad:
            summary += f" / 不一致 {len(bad)}"
        self.note(f"  {flag}  {case.id:<40} {case.cmd:<32} {summary}")
        for row in bad:
            self.note(f"        ← {row.case_id}：{_clip(row.note, 200)}")
        return rows

    def run_all(self) -> None:
        """跑全部 case（**严格按语料顺序**：3 条写入是「写 → 复原」的成对序列）。"""
        for case in self._golden.cases:
            self.run_case(case)

    # ----------------------------------------------------------------- 报告
    @staticmethod
    def summary(rows: Iterable[Row]) -> dict[str, int]:
        """按分类统计条数（4 桶全给，缺项记 0）。"""
        out = {cat: 0 for cat in CATEGORY_ORDER}
        for row in rows:
            out[row.category] = out.get(row.category, 0) + 1
        return out

    def lane_length_rows(self) -> list[Row]:
        """AC4 的 11 条 `laneLength` 比对行（`getAllLanesInfo` 全表，供报告逐条打印）。"""
        return [r for r in self.rows
                if r.kind == "num" and r.case_id.startswith("getAllLanesInfo")
                and r.case_id.endswith(".laneLength")]

    def other_lane_length_rows(self) -> list[Row]:
        """`getAllLanesInfo` 之外的 `laneLength` 行（`getSingleLaneInfo` 那条，只作旁证）。"""
        return [r for r in self.rows
                if r.kind == "num" and not r.case_id.startswith("getAllLanesInfo")
                and r.case_id.endswith(".laneLength")]

    def report(self) -> int:
        """打印逐条表与结论、落日志，返回退出码（0 全绿 / 1 有不一致）。"""
        counts = self.summary(self.rows)
        self.note()
        self.note("【按命令统计】")
        for cmd in COMMAND_KINDS:
            sub = [r for r in self.rows if r.cmd == cmd]
            c = self.summary(sub)
            self.note(
                f"  {cmd:<32} 一致={c[CAT_CONSISTENT]:<3} 不一致={c[CAT_MISMATCH]:<3}"
                f" 预期不一致={c[CAT_EXPECTED]:<3} 参考={c[CAT_REFERENCE]:<3}"
            )

        self.note()
        self.note("【AC4：getAllLanesInfo 的 laneLength 逐车道比对（容差 1e-4）】")
        lane_rows = self.lane_length_rows()
        for row in lane_rows:
            try:
                delta = abs(float(row.expected) - float(row.actual))
            except (TypeError, ValueError):
                delta = float("nan")
            ok = "OK" if row.category == CAT_CONSISTENT else "FAIL"
            self.note(f"  {ok}  {row.case_id:<44} 黄金={row.expected!r:<12} "
                      f"实际={row.actual!r:<12} delta={delta:.3g}")
        deltas = [abs(float(r.expected) - float(r.actual)) for r in lane_rows]
        max_delta = max(deltas) if deltas else float("nan")
        self.note(f"  车道数={len(lane_rows)}  max|delta|={max_delta:.3g}  "
                  f"（判据：{len(lane_rows)} 条全 OK 且 max|delta| < {NUM_TOLERANCE:g}）")
        for row in self.other_lane_length_rows():
            self.note(f"  旁证  {row.case_id:<44} 黄金={row.expected!r:<12} "
                      f"实际={row.actual!r:<12}")

        loud = [r for r in self.rows if not r.ok]
        self.note()
        self.note("【判失败明细（不一致）】")
        if not loud:
            self.note("  （无）")
        for row in loud:
            self.note(f"  [{row.category}] {row.case_id} ({row.cmd} / {row.kind})")
            self.note(f"      黄金值={_clip(_fmt(row.expected), 160)}")
            self.note(f"      实际值={_clip(_fmt(row.actual), 160)}")
            if row.note:
                self.note(f"      原因：{_clip(row.note, 240)}")

        expected_rows = [r for r in self.rows if r.category == CAT_EXPECTED]
        if expected_rows:
            self.note()
            self.note("【预期不一致（EXPECTED_DIFFS 白名单）】")
            for row in expected_rows:
                self.note(f"  [{row.category}] {row.case_id} ({row.cmd})")
                self.note(f"      黄金值={_fmt(row.expected)}（原版无串可抄）")
                self.note(f"      实际值={_clip(row.actual)}")
                self.note(f"      依据：{row.note}")

        reference_rows = [r for r in self.rows if r.category == CAT_REFERENCE]
        if reference_rows:
            self.note()
            self.note("【参考（动态量，跨实现不可比，仅记录）】")
            for row in reference_rows:
                self.note(f"  参考  {row.case_id:<48} "
                          f"黄金={_clip(_fmt(row.expected), 24):<24} "
                          f"实际={_clip(_fmt(row.actual), 24)}")

        self.note()
        self.note("【总计】")
        self.note(f"一致 {counts[CAT_CONSISTENT]} / 不一致 {counts[CAT_MISMATCH]}"
                  f" / 预期不一致 {counts[CAT_EXPECTED]} / 参考 {counts[CAT_REFERENCE]}"
                  f" / 合计 {len(self.rows)}")
        self.note("ALL GREEN" if not loud else f"FAILED {len(loud)}")
        self.write_log()
        return EXIT_OK if not loud else EXIT_FAILED

    def write_log(self) -> None:
        """把整段输出落日志（失败也落，便于定位）。"""
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


def _clip(text: str, limit: int = 88) -> str:
    """把过长的文本压成一行，便于表格对齐。"""
    flat = str(text).replace("\n", "\\n")
    return flat if len(flat) <= limit else flat[: limit - 3] + "..."


def _fmt(value: Any) -> str:
    """把黄金/实际值渲染成一行文本（字符串原样，其它用 JSON）。"""
    if value is None:
        return "（无黄金值，白名单项）"
    if isinstance(value, str):
        return value
    return json.dumps(value, ensure_ascii=False, sort_keys=True)


def _tail(path: Path, count: int = 8) -> list[str]:
    """读文件尾部若干行（服务端输出留证用；文件不存在时返回一行说明）。"""
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-count:]
    except OSError as exc:
        return [f"读取 {path} 失败: {exc}"]


# --------------------------------------------------------------------------- CLI
def _port_arg(text: str) -> int:
    """`--port` 校验：必须是 1..65535 的整数（超范围由 argparse 以退出码 2 拒绝）。"""
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"端口必须是整数：{text!r}")
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f"端口必须在 1..65535：{value}")
    return value


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    """命令行参数（默认值指向真实语料与 release exe，但都不是唯一选项）。"""
    ap = argparse.ArgumentParser(
        description="M3 路段/车道族 10 条命令的黄金响应对拍（真 socket，自起自停）。",
        epilog="退出码：0 全一致 / 1 有不一致 / 2 环境或启动失败。",
    )
    ap.add_argument("--orig", default="",
                    help="黄金语料路径（默认 <repo>/tools/golden/m3_roads.json）")
    ap.add_argument("--net", default="",
                    help="路网 XML（默认取语料 meta.net 的文件名，在训练端 roadNet 目录解析）")
    ap.add_argument("--port", type=_port_arg, default=DEFAULT_PORT,
                    help=f"服务端口（默认 {DEFAULT_PORT}；避开 7000/7021/7011-7014/7033/7034）")
    ap.add_argument("--dt", type=float, default=0.1, help="仿真步长（默认 0.1）")
    ap.add_argument("--exe", default="",
                    help="服务端可执行文件（默认 <repo>/target/release/liikesim-rs.exe）")
    ap.add_argument("--log", default="", help="日志路径（默认 <repo>/runs/m3_parity_diff.log）")
    ap.add_argument("--attach", action="store_true",
                    help="连一个已在跑的本实现（不负责起停、不复核端口释放）")
    ap.add_argument("--self-test", action="store_true",
                    help="只跑工具内自检（不起服务、不依赖 exe）")
    ap.add_argument("--keep-port", action="store_true",
                    help="调试用：结束时**不**杀服务进程（打印 PID）")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """入口：自检 → 读语料 → 起服务 → 预热 → 逐 case 对拍 → 收尾（杀进程 + 端口复核）。"""
    args = _parse_args(argv)
    root = _repo_root()
    golden_path = Path(args.orig) if args.orig else default_golden_path()

    print("=" * 78)
    print("T-307 黄金响应对拍：M3 路段/车道族 10 条命令（真 socket）")
    print(f"orig={golden_path}")
    print("=" * 78)

    try:
        golden = load_golden(golden_path)
    except RuntimeError as exc:
        print(f"[env] {exc}", file=sys.stderr)
        return EXIT_ENV

    self_rc = run_self_test(golden)
    if self_rc != EXIT_OK:
        print("[env] 工具内自检失败，放弃对拍（避免用坏口径判平价）", file=sys.stderr)
        return EXIT_ENV
    if args.self_test:
        print("[exit] 0（仅自检）")
        return EXIT_OK

    problems = validate_golden(golden)
    if problems:
        print("[env] 黄金语料不完整（AC3/AC4/AC5 前提）：", file=sys.stderr)
        for p in problems:
            print(f"      {p}", file=sys.stderr)
        return EXIT_ENV

    exe = Path(args.exe) if args.exe else root / "target" / "release" / "liikesim-rs.exe"
    net = resolve_net(golden.meta.get("net"), args.net)
    log_path = Path(args.log) if args.log else root / "runs" / "m3_parity_diff.log"
    server_log = log_path.with_name(f"{log_path.stem}_server{log_path.suffix}")

    print(f"net={net}")
    print(f"exe={exe}")
    print(f"port={args.port}  dt={args.dt}  warmup={golden.warmup_steps} 步  log={log_path}")
    print(f"比对项 {len(golden.cases)} 条（含写后回读）；"
          f"语料共 {len(golden.cases)} case / 命令 {len(COMMAND_KINDS)} 条")

    if not args.attach:
        if not exe.exists():
            print(f"[env] 找不到服务端可执行文件：{exe}\n"
                  f"      先 cargo build --release，或用 --exe 指定。", file=sys.stderr)
            return EXIT_ENV
        if not str(net) or not net.exists():
            print(f"[env] 找不到路网文件：{net}（可用 --net 指定）", file=sys.stderr)
            return EXIT_ENV
        busy = _port_report(args.port)
        if busy:
            print(f"[env] 端口 {args.port} 已被占用（换 --port，或先停掉占用进程）：",
                  file=sys.stderr)
            for line in busy:
                print(f"      {line}", file=sys.stderr)
            return EXIT_ENV

    dropped = sorted(k for k in os.environ if k.startswith("LS_"))
    if dropped and not args.attach:
        print(f"[env] 已剔除继承的开关环境变量：{dropped}（验默认构建行为）")

    client: ProtoSocket | None = None
    run: ParityRun | None = None
    proc: subprocess.Popen[str] | None = None
    sink: TextIO | None = None
    exit_code = EXIT_ENV
    try:
        server_log.parent.mkdir(parents=True, exist_ok=True)
        if args.attach:
            client = _connect(args.port)
        else:
            sink = open(server_log, "w", encoding="utf-8")  # noqa: SIM115 - 跨整个 run 生命周期
            proc = _start_server(exe, net, args.port, args.dt, sink)
            client = _connect(args.port)
        run = ParityRun(client, golden, log_path)
        run.prepare(golden.warmup_steps)
        run.run_all()
        exit_code = run.report()
    except (RuntimeError, ConnectionError, OSError) as exc:
        print(f"[env] 对拍中止：{exc}", file=sys.stderr)
        if run is not None:
            run.note(f"[env] 对拍中止：{exc}")
            run.write_log()
        exit_code = EXIT_ENV
    finally:
        if args.attach or args.keep_port:
            if client is not None:
                client.close()
            if args.keep_port and proc is not None:
                print(f"[cleanup] --keep-port：保留服务进程 PID={proc.pid}（端口未复核）")
        else:
            # 先杀进程再关客户端：进程被 /F 结束会让连接直接 RST，客户端侧不留 TIME_WAIT
            if proc is not None:
                _kill_tree(proc.pid)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    proc.kill()
            if client is not None:
                client.close()
            released, busy_lines = _wait_port_free(args.port)
            print(f"[cleanup] taskkill /F /T /PID {proc.pid if proc else '?'} 已执行；"
                  f"netstat 复核本地端口 {args.port}：{'已释放' if released else '仍被占用'}")
            if not released:
                for line in busy_lines:
                    print(f"          {line}")
                if exit_code == EXIT_OK:
                    exit_code = EXIT_FAILED
        if sink is not None:
            sink.close()

    if not args.attach:
        tail = _tail(server_log)
        if tail:
            print(f"[server] 输出尾部（{server_log.name}）：")
            for line in tail:
                print(f"          {line}")

    print(f"[exit] {exit_code}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
