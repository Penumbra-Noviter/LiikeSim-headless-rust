#!/usr/bin/env python
"""m2_parity_diff.py —— 逐命令族的**黄金响应对拍**（M2 信号族 T-212 起步，M4 检测器族 T-416 复用）。

为什么 M4 复用本文件而不是再写一份
--------------------------------
M3 已经交过一次学费（`m1_parity_diff.py` → `m3_parity_diff.py` 是第 2 份几乎同构的实现，
成了 `TECH_DEBT.md` TD-51「第 N 份重复实现」的样本）。本文件的比对原语三模式
（`exact` / `json_semantic` / `set_text`）、白名单机制、端口清理、逐 case 复位逻辑
与命令族无关；M4 需要的差异只有**命令清单 / 必覆盖标签 / 报告标题**（以及两份语料
天然不同的负例下限与「每条命令是否必须有成功样本」）。故 T-416 做的是**把这几处从硬编码
改成 `meta` 驱动**，而不是新建 `m4_parity_diff.py`（票面 AC5：复用受阻才允许新建）。

语料驱动的键（T-416 AC5；**缺任何一个键时逐字退回 M2 基线常量**）
------------------------------------------------------------------
| `meta` 键 | 缺省（= M2 基线，等价性由 AC4 判：`--self-test` + 完整 run 全绿） |
|---|---|
| `title` | `DEFAULT_TITLE`（原 M2 报告抬头串） |
| `commands` | `SIGNAL_COMMANDS`（M2 的 7 条） |
| `required_covers` | `REQUIRED_COVERS`（M2 的 10 个标签） |
| `min_negatives` | 11（M2 验收 1 的原文下限） |
| `require_success_per_command` | `True`（M2「7 条各 ≥1 成功项」） |
| `port` / `log` / `net` / `step` | `DEFAULT_PORT`(7034) / `runs/m2_parity_diff.log` / 无 / 0.1 |
| `reset` | 无（每个 case 前不重放复位） |

另一条与 M2 无关、但任何语料都成立的新判据：**`meta.commands` 里每条命令必须至少有一条
case**（防止语料与它自称覆盖的命令集脱节）。M2 满足该判据 ⇒ 不改变 M2 的判定结果。

工作原理
--------
`tools/golden/m2_signals.json` 是从 `.scratch/m2-signals/evidence/probe-signals.json`
**机械搬运**来的黄金语料（原版在线实测的全部成功串 / 错误串 / JSON 结构，未新增任何未测值）。
本工具起本实现的 `serve`（独立端口 7034，剔除继承的 `LS_*` 以验默认构建），按每个 case
的 `setup` + 复位序列重放同一命令序列，再逐项比对：

| 分类 | 含义 | 是否失败 |
|---|---|---|
| `一致` | 取值按该项 `mode` 判定相等 | 否 |
| `容差内` | 浮点差在容差内（本族**全是整数**，该桶恒 0，保留仅为对齐 M1 契约） | 否 |
| `不一致` | 逐字/结构/集合不符 | **是（退出码 1）** |
| `预期不一致` | 白名单项（本批只有 D2/D3 两处刻意偏离，原版无对应黄金值） | 否（逐条列出） |
| `本实现未实现` | 该命令返回 `请求失败：未实现 …` 或连接断开 | 否（列入未覆盖） |
| `未覆盖` | 黄金 case 无法在协议层触发（如 D2 需环断裂路网）或前置 setup 失败 | 否（列入未覆盖） |

比对口径由每个 case 的 `mode` 决定（**写死在语料里，不只靠肉眼**）：

- `exact` —— 逐字相等（3 条写入命令的成功串 + 全部错误串）；
- `json_semantic` —— 解析成 JSON 后**键集合 + 值**相等：**键序无关**，键多一个/少一个、
  值类型 `1`→`1.0` 均判 `不一致`（Java 侧全是 `Integer`，浮点化就是契约漂移）；
- `set_text` —— Java `List.toString()` 文本：先验**形态**（`^\\[.*\\]$`、逗号+空格、**无引号**），
  再**按集合**比（原版顺序是 `HashMap.keySet()`，不可依赖）。

**白名单纪律**：`EXPECTED_DIFFS` 只有三个键 —— D2 / D3 / M4A（自检里的精确相等断言同此）。
D3 只放行「`请求失败：`前缀」这一条自定契约，其判据是「**原版关连接、无串可抄**」
（`ClientHandler` 只捕 `IOException`）—— NPE / NFE / ISE 三类都落在其中，M6 的行人外层
解析失败与非机动车恒未绑定据此沿用 D3（T-601d1 推广；白名单**不扩键**）；
D2 在默认路网不可触发，标 `untriggerable` 归「未覆盖」；
M4A 只放行 M4 检测器族的**跨 `start` 累积残留 + Java HashMap 桶序**两类非契约差异
（理由须同时给出这两条依据，自检强制）。
**不得**用白名单给未定论差异放行 —— 验收 3 的可失败性自检就是为此而设。

用法
----
    python tools/m2_parity_diff.py                     # 自检 → 起服务(7034) → 对拍 → 退出码
    python tools/m2_parity_diff.py --self-test         # 只跑工具内自检（不起服务）
    python tools/m2_parity_diff.py --port 7035 --net <其它路网.xml>
    python tools/m2_parity_diff.py --attach            # 连一个已在跑的本实现（不负责起停）
    python tools/m2_parity_diff.py --golden <语料>      # 换一份黄金语料（默认 tools/golden/m2_signals.json）
    python tools/m2_parity_diff.py --golden tools/golden/m4_datacapture/m4_dcp.json    # M4 带采集点
    python tools/m2_parity_diff.py --golden tools/golden/m4_datacapture/m4_empty.json  # M4 空采集点表

M4 两条命令不需要 `--port` / `--net` / `--log`：端口、日志名、路网都写在语料 `meta` 里
（两份 M4 语料的端口是 7036 / 7037，互不冲突）。

退出码
------
0  全部一致（结尾打印 `ALL GREEN`）
1  存在 `不一致`
2  环境/启动失败（exe 不在、端口被占、服务未就绪、连接断开、黄金语料不可读）

日志：`runs/m2_parity_diff.log`（`runs/` 在 `.gitignore`）；服务端子进程输出写同目录
`m2_parity_diff_server.log`（不用管道：`println!` 遇 EPIPE 会 panic）。

口径说明
--------
- **动态量处置**：`currentPhaseId` 随仿真推进、`isCyclePoint` 恒 0（共识 §4.4）。
  每个 case 前显式重放 `meta.reset`（相位 1 / `GGG` / 20 s）再跑 `setup`，**不跑 tick**。
- `setPhaseState` / `setPhaseDuration` 的灯色对车辆生效延迟到下一次 `phaseChange()`
  （原版不调 `connectionSignalChange`），故`读面`只断协议字段，不断车辆行为。
- **不碰** `runs/` 下的任何基准数据（G1 纪律），也不跑 `traj_diag`。
- 黄金语料默认路径是 `tools/golden/`（**版本控制 + 可 diff**），不是共识 §6 G5 原先设想的
  "放在 `runs/` 下的语料文件" —— 那个目录在 `.gitignore` 域内，会被清理且 CI 不可复现。
  `runs/` 仅作为历史背景出现在本段说明里，**默认路径不读 `runs/`**。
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
    "CAT_TOLERANCE",
    "CAT_MISMATCH",
    "CAT_EXPECTED",
    "CAT_SOFT",
    "CAT_OURS_MISSING",
    "CAT_UNCOVERED",
    "EXPECTED_DIFFS",
    "DEFAULT_MIN_NEGATIVES",
    "DEFAULT_PORT",
    "DEFAULT_TITLE",
    "Case",
    "Row",
    "ProtoSocket",
    "compare_case",
    "load_golden",
    "main",
    "run_self_test",
]

# --------------------------------------------------------------------------- 常量
DEFAULT_PORT = 7034

#: 报告抬头默认串（M2 基线原文；语料 `meta.title` 存在时以语料为准）。
DEFAULT_TITLE = "T-212 黄金响应对拍：M2 信号族 7 条命令（真 socket）"

#: 负例数下限的默认值（M2 验收 1 原文：负例 ≥ 11；语料 `meta.min_negatives` 可覆盖）。
DEFAULT_MIN_NEGATIVES = 11

#: **预期不一致白名单**（`expected_diff` 标签 → 理由）。
#: 三键 = M2 的两处**刻意偏离**（原版无对应黄金值，已由用户裁决登记）+ M4 的一处
#: **不可观测场景**（T-416 AC6 明令登记）。**不允许**把未定论差异塞进来当门禁放行 ——
#: 新增条目必须同时有文档登记，`run_self_test` 对键集合做精确相等断言（防走私）。
EXPECTED_DIFFS: dict[str, str] = {
    "D2": "共识 §10-D2：`setPhaseDuration` 相位环断裂时原版死循环/NPE，无串可抄；"
          "本实现返回 `设置信号灯相位持续时间失败：相位配置错误：相位{id}的下一相位不存在`",
    "D3": "共识 §10-D3（M2 立、M6 T-601d1 推广判据）：D3 的判据**不是**「缺必填键」这一种形态，"
          "而是「**原版关连接、无串可抄**」—— `ClientHandler` 只捕 `IOException`"
          "（`socket/ClientHandler.java:29-43`），任何未捕获的 `RuntimeException` 都会终结该连接、"
          "客户端读到 EOF、**零响应**。NPE（缺键）/ `NumberFormatException`（坏值）/ "
          "`IllegalStateException`（非机动车运行管理器恒未绑定）三类都落在同一判据内 ⇒ "
          "本实现一律返回 `请求失败：<原因>`（不 panic、不断连接）。M6 的行人外层解析失败与"
          "非机动车 5 条据此沿用 D3，**不新增白名单键**。",
    "M4A": "spec §10.1 把「跨 `start` 累积」列为 Out of Scope + 共识 §2.2「本架构无路网重载 ⇒ "
           "该场景不可观测」：原版 `[17, 5, 7, 8, 9, 30]` 是前三个路网 dcNo 的**累积残留**"
           "（`7/8/9` 来自 with_dcp 路网，见 orig_responses.json 的 cross_insert 相位），"
           "且顺序是 Java `HashMap` 桶序（共识 §4.2：容量依赖、非契约）；本实现按当前路网"
           "返回 `[7, 8, 9]` —— 两条理由（累积残留 + 桶序）缺一都不能解释该差异。",
}

CAT_CONSISTENT = "一致"
CAT_TOLERANCE = "容差内"
CAT_MISMATCH = "不一致"
CAT_EXPECTED = "预期不一致"
CAT_SOFT = "本实现未实现"
CAT_UNCOVERED = "未覆盖"

CATEGORY_ORDER: tuple[str, ...] = (
    CAT_CONSISTENT, CAT_TOLERANCE, CAT_MISMATCH, CAT_EXPECTED, CAT_SOFT, CAT_UNCOVERED,
)

#: 判失败的分类。**只有** `预期不一致`（白名单）与 `未覆盖`（语料显式标 `untriggerable`）
#: 不算失败；`本实现未实现` 也算失败 —— 本批 7 条命令已全部落地，
#: 运行期突然变成「未实现」就是回归，绝不能靠「未覆盖」静默放行。
FAIL_CATEGORIES: tuple[str, ...] = (CAT_MISMATCH, CAT_SOFT)

#: Java `List.toString()` 形态：`[a, b]` / `[]`（逗号**后跟一个空格**）。
JAVA_LIST_RE = re.compile(r"^\[(?:[^,\[\]]+(?:, [^,\[\]]+)*)?\]$")

#: `getSingleTrafficLightInfo` 的三个合法属性（共识 §3.1，与 `src/signal_api.rs::LIGHT_ATTRS` 同源）。
LIGHT_ATTRS: tuple[str, ...] = ("currentPhaseId", "isCyclePoint", "phases")

#: 7 条信号族命令（票面：读取 4 + 写入 3）。
SIGNAL_COMMANDS: tuple[str, ...] = (
    "getTrafficLightIdList",
    "getSingleTrafficLightInfo",
    "getMultipleTrafficLightsInfo",
    "getAllTrafficLightsInfo",
    "setCurrentPhaseId",
    "setPhaseState",
    "setPhaseDuration",
)

#: 验收 1 要求的负例覆盖标签（缺一条即黄金语料不完整）。
REQUIRED_COVERS: tuple[str, ...] = (
    "colon_asymmetry",        # 两条冒号不对称错误串
    "attributes_not_list",    # attributes 三态
    "attributes_non_string",
    "attributes_unknown",
    "idlist_not_list",        # trafficLightIdList 两态
    "idlist_non_number",
    "state_len_mismatch",     # state 两态
    "state_bad_char",
    "dur_zero",               # duration<=0 两态
    "dur_negative",
)

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 2


# --------------------------------------------------------------------------- 数据类
@dataclass
class Case:
    """黄金语料里的一条比对项（与 `tools/golden/m2_signals.json` 的 `cases[i]` 同构）。"""

    id: str
    cmd: str
    params: dict[str, Any]
    mode: str
    kind: str
    expected: Any
    setup: list[dict[str, Any]] = field(default_factory=list)
    expected_diff: str = ""
    untriggerable: bool = False
    covers: list[str] = field(default_factory=list)
    expect_prefix: str = ""
    note: str = ""
    #: `shape` 模式的自述上下文（`{"size": 5.0, "center": [100.0, 200.0]}`）：
    #: 半径区间判据由它算出。只有 `mode == "shape"` 的 case 需要它。
    shape: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> Case:
        """从 JSON 字典构造（缺字段给安全默认，不抛 `KeyError`）。"""
        return cls(
            id=str(raw.get("id", "")),
            cmd=str(raw.get("cmd", "")),
            params=raw.get("params") or {},
            mode=str(raw.get("mode", "exact")),
            kind=str(raw.get("kind", "success")),
            expected=raw.get("expected"),
            setup=list(raw.get("setup") or []),
            expected_diff=str(raw.get("expected_diff") or ""),
            untriggerable=bool(raw.get("untriggerable") or False),
            covers=list(raw.get("covers") or []),
            expect_prefix=str(raw.get("expect_prefix") or ""),
            note=str(raw.get("note") or ""),
            shape=raw.get("shape") or {},
        )


@dataclass
class Row:
    """一条对拍结果：黄金值 vs 本实现实际值 + 分类。"""

    case_id: str
    cmd: str
    mode: str
    expected: Any
    actual: Any
    category: str
    note: str = ""

    @property
    def ok(self) -> bool:
        """是否属于「不算失败」的分类（一致 / 容差内 / 预期不一致）。"""
        return self.category not in FAIL_CATEGORIES


@dataclass
class Golden:
    """整份黄金语料：`meta`（复位序列 + 路网 + 语料驱动键）与 `cases`。

    下面几个 `meta` 访问器就是 T-416 AC5 的「语料驱动入口」：**键缺失时逐字退回 M2
    基线常量**（M2 语料没有这些键 ⇒ 行为与 T-212 基线相同，等价性由 AC4 判定）；
    键存在时以语料为准（M4 的两份语料各自声明命令集、覆盖标签、端口、路网）。
    """

    meta: dict[str, Any]
    cases: list[Case]

    @property
    def reset(self) -> list[dict[str, Any]]:
        """每个 case 之前要重放的复位序列（回到 XML 构型，消除时序抖动）。"""
        return list(self.meta.get("reset") or [])

    @property
    def title(self) -> str:
        """报告抬头（`meta.title`，缺省 = M2 基线串 `DEFAULT_TITLE`）。"""
        return str(self.meta.get("title") or DEFAULT_TITLE)

    @property
    def commands(self) -> tuple[str, ...]:
        """本语料自称覆盖的命令集（`meta.commands`，缺省 = M2 的 `SIGNAL_COMMANDS`）。"""
        raw = self.meta.get("commands")
        if not isinstance(raw, list) or not raw:
            return SIGNAL_COMMANDS
        return tuple(str(name) for name in raw)

    @property
    def required_covers(self) -> tuple[str, ...]:
        """必须出现的覆盖标签（`meta.required_covers`，缺省 = M2 的 `REQUIRED_COVERS`）。"""
        raw = self.meta.get("required_covers")
        if not isinstance(raw, list) or not raw:
            return REQUIRED_COVERS
        return tuple(str(tag) for tag in raw)

    @property
    def min_negatives(self) -> int:
        """负例条数下限（`meta.min_negatives`，缺省 11 = M2 验收 1 原文）。"""
        try:
            return int(self.meta.get("min_negatives"))
        except (TypeError, ValueError):
            return DEFAULT_MIN_NEGATIVES

    @property
    def require_success_per_command(self) -> bool:
        """是否要求「每条命令 ≥1 条成功项」（`meta` 缺省 `True` = M2 验收 1 原文）。

        M4 的 `m4_empty.json` 显式设 `False`：空采集点表下 `getSingle` / `getMultiple`
        **结构上不可能**有成功路径，这不是放宽而是把语料的事实写清楚。
        """
        raw = self.meta.get("require_success_per_command")
        return True if raw is None else bool(raw)

    @property
    def port(self) -> int:
        """服务端口（`meta.port`，缺省 7034；两份 M4 语料用 7036 / 7037 互不撞端口）。"""
        try:
            value = int(self.meta.get("port"))
        except (TypeError, ValueError):
            return DEFAULT_PORT
        return value if 1 <= value <= 65535 else DEFAULT_PORT

    def net_path(self, root: Path) -> Path:
        """路网路径（`meta.net`；相对路径按**仓库根**解析 ⇒ 语料可带着路网一起 clone）。"""
        raw = str(self.meta.get("net") or "")
        if not raw:
            return Path("")
        path = Path(raw)
        return path if path.is_absolute() else root / path

    def log_path(self, root: Path) -> Path:
        """日志路径（`meta.log`；相对路径按仓库根解析，缺省 `runs/m2_parity_diff.log`）。"""
        raw = str(self.meta.get("log") or "")
        if not raw:
            return root / "runs" / "m2_parity_diff.log"
        path = Path(raw)
        return path if path.is_absolute() else root / path


# --------------------------------------------------------------------------- 比较原语
def _strip_text(value: Any) -> str:
    """把黄金/实际值归一成可比文本（非字符串用 JSON 序列化，便于诊断）。"""
    if isinstance(value, str):
        return value.strip()
    return json.dumps(value, ensure_ascii=False, sort_keys=True)


def compare_exact(expected: Any, actual: Any) -> tuple[bool, str]:
    """`exact` 口径：两端文本**逐字相等**（只去行尾空白，不做子串包含）。

    >>> compare_exact("设置信号灯相位成功", "设置信号灯相位成功")
    (True, '')
    >>> compare_exact("设置信号灯相位成功", "设置信号灯相位成功2")[0]
    False
    """
    e, a = _strip_text(expected), _strip_text(actual)
    if e == a:
        return True, ""
    return False, f"逐字不符（期望 {e!r}，实际 {a!r}）"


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
    """递归列出两棵 JSON 树的差异（键集合 + 类型 + 值），返回人类可读的差异列表。

    类型**严格**：`1` 与 `1.0` 视为不同（Java 侧全是 `Integer`，浮点化即契约漂移）。
    键序不参与比较（`dict` 迭代按 `sorted`，与原版 `HashMap` 序无关）。
    """
    te, ta = _json_type_name(expected), _json_type_name(actual)
    if type(expected) is not type(actual):
        return [f"{path}: 类型 {te} → {ta}（{expected!r} vs {actual!r}）"]
    if isinstance(expected, dict):
        missing = sorted(set(expected) - set(actual))
        extra = sorted(set(actual) - set(expected))
        out: list[str] = []
        if missing:
            out.append(f"{path}: 缺键 {missing}")
        if extra:
            out.append(f"{path}: 多键 {extra}")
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
        return [f"{path}: 值 {expected!r} → {actual!r}"]
    return []


def compare_json_semantic(expected: Any, actual: Any) -> tuple[bool, str]:
    """`json_semantic` 口径：解析成 JSON 后比**键集合 + 值**（键序无关，类型严格）。

    >>> compare_json_semantic('{"a":1,"b":2}', '{"b":2,"a":1}')
    (True, '')
    >>> compare_json_semantic('{"a":1}', '{"a":1.0}')[0]   # int → float 判不一致
    False
    """
    def parse(value: Any, side: str) -> tuple[Any, str]:
        """把一侧取值解析成 JSON 树；已是 dict/list 则原样返回，解析失败给原因。"""
        if isinstance(value, (dict, list)):
            return value, ""
        text = value.strip()
        try:
            return json.loads(text), ""
        except (json.JSONDecodeError, TypeError) as exc:
            return None, f"{side}不是合法 JSON（{exc}）：{text[:80]!r}"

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


def parse_java_list(text: str) -> tuple[list[str] | None, str]:
    """把 Java `List.toString()` 文本解析成元素列表；形态不符返回 `(None, 原因)`。

    形态要求（原版 `ArrayList.toString()`）：`[a, b]`——方括号包裹、`", "` 分隔、
    元素**无引号**、空表 `[]`。训练侧按 `strip("[]").split(",")` 消费，多一个引号即脏数据。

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
    return [token for token in inner.split(", ")], ""


def compare_set_text(expected: Any, actual: Any) -> tuple[bool, str]:
    """`set_text` 口径：验 Java List **形态** + **按集合**比（顺序不可依赖）。

    原版 `getTrafficLightIdList` 的顺序来自 `HashMap.keySet()` ⇒ `[2, 1]` 仍判一致；
    但形态必须是 Java List 文本（含引号即判不一致）。

    >>> compare_set_text("[1, 2]", "[2, 1]")
    (True, '')
    >>> compare_set_text("[1, 2]", '["1", "2"]')[0]   # 含引号
    False
    """
    exp_text = _strip_text(expected)
    act_text = _strip_text(actual)
    tokens, why = parse_java_list(act_text)
    if tokens is None:
        return False, f"形态不符：{why}（实际 {act_text!r}）"
    exp_tokens, why_exp = parse_java_list(exp_text)
    if exp_tokens is None:
        return False, f"黄金值形态异常（语料缺陷）：{why_exp}（{exp_text!r}）"
    if sorted(tokens) != sorted(exp_tokens):
        return False, f"集合不符（期望 {sorted(exp_tokens)}，实际 {sorted(tokens)}）"
    return True, ""


# --------------------------------------------------------------------------- shape 模式
#: `obstaclePoints` 形态判据的角度容差（弧度）。
#:
#: **不是** `1e-6`，原因是数学上不可达：两侧都把顶点序列化成 **4 位小数文本**
#: （`roundDouble(v, 4)`）⇒ 坐标被量化到 `1e-4 m`。半径 `r` 处由该量化引入的极角误差上界
#: 约 `(1e-4/2)/r`；`r` 最小 `0.7·size`，`size = 5` ⇒ `r_min = 3.5` ⇒ 上界 ≈ `1.4e-5 rad`。
#: 实测原版多边形最大角度偏差 **1.19e-5 rad**（见 evidence/T-501c.md §5）。
#: 取 `1e-4 rad`（≈7 倍余量）：仍远严于该不变量的判据力 —— 真加了抖动会到 `1e-2` 量级。
SHAPE_ANGLE_TOL = 1e-4

#: 半径判据的相对容差（4 位小数舍入在 `r ≈ 6.5` 处约 `7e-5 m`，相对 `1.1e-5`）。
SHAPE_RADIUS_TOL = 1e-4

#: 顶点数的合法区间（源码 `(int)(Math.random()*8.0)+6`）。
SHAPE_MIN_VERTICES, SHAPE_MAX_VERTICES = 6, 13

#: 半径系数区间（源码 `rockSize * (0.7 + Math.random()*0.6)`）。
SHAPE_RADIUS_LO, SHAPE_RADIUS_HI = 0.7, 1.3


def _is_number(value: Any) -> bool:
    """JSON 数字（`bool` 不算数字 —— 与 [`_json_type_name`] 同口径）。"""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def check_points_shape(points: Any, size: float, center: tuple[float, float] | None,
                       where: str) -> tuple[bool, str]:
    """验一串 `obstaclePoints` 的三条**源码级不变量**（[`compare_shape`] 的内核）。

    这是 `shape` 模式的全部判据力所在。三条不变量（`CONSENSUS.md` §3-b / §4.3）：

    1. **顶点数 ∈ `[6,13]`** —— 源码 `(int)(Math.random()*8.0)+6`；
    2. **相邻顶点极角差 == `2π/n`**（容差 [`SHAPE_ANGLE_TOL`]）—— 角度 `2πi/n` **无抖动**；
    3. **每顶点到中心点的距离 ∈ `[0.7·size, 1.3·size]`**（容差 [`SHAPE_RADIUS_TOL`]）
       —— 源码 `rockSize * (0.7 + Math.random()*0.6)`。中心点缺省取首顶点的参照原点
       （即局部坐标原点）时不判半径。

    **不检验**「具体顶点坐标」：原版用 `Math.random()`、本仓用确定性 LCG ⇒ 两侧形状
    必然不同，逐位比会把 LCG 种子写死进黄金语料，失去与原版对照的意义（票面契约 C）。

    返回 `(ok, 原因)`；`原因` 指明**哪条不变量**在哪失败。
    """
    if not isinstance(points, list):
        return False, f"{where}: 不是数组（{_json_type_name(points)}）"
    n = len(points)
    if n == 0:
        return False, f"{where}: 空顶点数组"
    if not (SHAPE_MIN_VERTICES <= n <= SHAPE_MAX_VERTICES):
        return False, (f"{where}: 顶点数 {n} 不在 [{SHAPE_MIN_VERTICES},{SHAPE_MAX_VERTICES}]"
                       f"（源码 (int)(rand*8)+6）")

    # ① 每个元素必须是二元数字对
    pairs: list[tuple[float, float]] = []
    for i, item in enumerate(points):
        if not isinstance(item, list):
            return False, f"{where}[{i}]: 不是数组（{_json_type_name(item)}）"
        if len(item) != 2:
            return False, f"{where}[{i}]: 元素数 {len(item)} != 2（每顶点必须是 [x, y]）"
        if not (_is_number(item[0]) and _is_number(item[1])):
            return False, (f"{where}[{i}]: 分量不是数字"
                           f"（{_json_type_name(item[0])} / {_json_type_name(item[1])}）")
        pairs.append((float(item[0]), float(item[1])))

    # ② 相邻顶点极角差 == 2π/n
    #    用「中心点」作参照：有 center 用它，否则用首顶点所在的原点（point - center）
    ref = center if center is not None else (0.0, 0.0)
    angles: list[float] = []
    for x, y in pairs:
        dx, dy = x - ref[0], y - ref[1]
        a = math.atan2(dy, dx)
        if a < 0:
            a += 2.0 * math.pi
        angles.append(a)
    step = 2.0 * math.pi / n
    for i in range(n):
        # 相邻差按 (a[i+1] - a[i]) mod 2π 取，末项回绕到首项
        delta = (angles[(i + 1) % n] - angles[i]) % (2.0 * math.pi)
        if abs(delta - step) > SHAPE_ANGLE_TOL:
            return False, (f"{where}: 第 {i}→{(i + 1) % n} 个顶点的极角差 {delta:.9f} rad "
                           f"!= 2π/{n} = {step:.9f} rad（容差 {SHAPE_ANGLE_TOL:g}）"
                           f" —— 角度必须等分、无抖动")

    # ③ 每顶点半径 ∈ [0.7·size, 1.3·size]
    if size is not None and center is not None:
        lo, hi = SHAPE_RADIUS_LO * size, SHAPE_RADIUS_HI * size
        tol = SHAPE_RADIUS_TOL * max(abs(size), 1.0)
        for i, (x, y) in enumerate(pairs):
            r = math.hypot(x - center[0], y - center[1])
            if not (lo - tol <= r <= hi + tol):
                return False, (f"{where}[{i}]: 半径 {r:.6f} 不在 "
                               f"[{SHAPE_RADIUS_LO}·size, {SHAPE_RADIUS_HI}·size] = "
                               f"[{lo:.6f}, {hi:.6f}]（容差 {tol:g}）"
                               f" —— size={size}、center={list(center)}")
    return True, ""


def _shape_context(case: "Case") -> tuple[float | None, tuple[float, float] | None]:
    """从语料的 `shape` 自述里取 `(size, center)`（缺失则返回 `(None, None)`）。

    `shape` 是**语料自述**：`{"size": 5.0, "center": [100.0, 200.0]}`。
    缺 `size` 或 `center` ⇒ 半径判据跳过（角度与顶点数仍判）——
    宁可少一条判据，也不许用猜出来的 size 制造假红。
    """
    raw = getattr(case, "shape", None) or {}
    if not isinstance(raw, dict):
        return None, None
    size = raw.get("size")
    center = raw.get("center")
    size = float(size) if _is_number(size) else None
    if isinstance(center, list) and len(center) == 2 and all(_is_number(v) for v in center):
        return size, (float(center[0]), float(center[1]))
    return size, None


def compare_shape(case: "Case", expected: Any, actual: Any) -> tuple[bool, str]:
    """`shape` 口径：**形态级**比对（第 4 种模式，T-501c 新增）。

    ## 为什么不逐位比

    `obstaclePoints` 的形状由**随机源**决定：原版是 `Math.random()`、本仓是确定性 LCG
    ⇒ 同样输入两侧得到**必然不同**的多边形。逐位比会把本仓的 LCG 种子写死进黄金语料，
    从此语料只能证明「实现没变」，不能证明「与原版一致」（`CONSENSUS.md` §4.3）。

    ## 判据

    * 两侧都必须是**单层 JSON 对象**，键集合相等（多键/少键即不一致）；
    * 键值为 `obstaclePoints` 形态（`[[num,num],…]`）⇒ 只断三条不变量
      （顶点数 / 角度等分 / 半径区间，见 [`check_points_shape`]）；**两侧各自验**，
      任一侧违约都判不一致；
    * 其它键 ⇒ 走 [`_json_diff`] 递归逐值比较（**不放松**，与 `json_semantic` 同一套
      类型严格口径：`obstacleType` / `obstacleCenterPoint` 必须逐值相等）。
      **内层不是对象**（标量 / 数组）时同样走 `_json_diff`，不再回落到
      `compare_json_semantic` —— 那里的入参是原文而非已解析值（同值判红 + 非 str 标量抛
      `AttributeError`，两条都是本函数被 `T-03` 修掉的假红/逃逸路径）。

    >>> class _C: shape = {"size": 5.0, "center": [0.0, 0.0]}
    >>> compare_shape(_C(), '{"Rock_0":{"obstacleType":"落石"}}',
    ...               '{"Rock_0":{"obstacleType":"落石"}}')
    (True, '')
    """
    def parse(value: Any, side: str) -> tuple[Any, str]:
        """把一侧取值解析成 JSON 树；已是 dict/list 则原样返回。"""
        if isinstance(value, (dict, list)):
            return value, ""
        text = str(value).strip()
        try:
            return json.loads(text), ""
        except (json.JSONDecodeError, TypeError) as exc:
            return None, f"{side}不是合法 JSON（{exc}）：{text[:80]!r}"

    exp, err_e = parse(expected, "黄金值")
    if err_e:
        return False, err_e
    act, err_a = parse(actual, "实际值")
    if err_a:
        return False, err_a

    if not isinstance(exp, dict) or not isinstance(act, dict):
        return False, (f"shape 模式要求两侧都是单层 JSON 对象，实得 "
                       f"{_json_type_name(exp)} / {_json_type_name(act)}")

    missing = sorted(set(exp) - set(act))
    extra = sorted(set(act) - set(exp))
    if missing:
        return False, f"$: 缺键 {missing}"
    if extra:
        return False, f"$: 多键 {extra}"

    size, center = _shape_context(case)
    # `obstaclePoints` 的路径识别：顶层 id → 内层 "obstaclePoints"
    for top_key in sorted(exp):
        inner_e, inner_a = exp[top_key], act[top_key]
        if not isinstance(inner_e, dict) or not isinstance(inner_a, dict):
            # 两侧都已是**解析后的 JSON 值**（标量 / 数组），不是响应文本。此处**不得**再走
            # `compare_json_semantic`：它假定入参是原文，会 `value.strip()`（非 str 标量 ⇒
            # `AttributeError` 逃出 `main`，破三值退出码契约）或把 `"落石"` 再 `json.loads`
            # 一次（同值两侧被判「不是合法 JSON」⇒ 假红）。故与顶层走同一条 `_json_diff`
            # 递归入口：类型/键集合/值都严格，且接受已解析值。
            diffs = _json_diff(inner_e, inner_a, f"$.{top_key}")
            if diffs:
                return False, "；".join(diffs[:6]) + ("…" if len(diffs) > 6 else "")
            continue
        keys_e, keys_a = sorted(inner_e), sorted(inner_a)
        if keys_e != keys_a:
            return False, (f"$.{top_key}: 内层键集合不符（期望 {keys_e}，实际 {keys_a}）")
        for attr in keys_e:
            path = f"$.{top_key}.{attr}"
            if attr == "obstaclePoints":
                # 形态级：两侧各自验三条不变量
                for side, value in (("黄金值", inner_e[attr]), ("实际值", inner_a[attr])):
                    ok, why = check_points_shape(value, size, center, f"{path}（{side}）")
                    if not ok:
                        return False, why
            else:
                # 其它属性**不放松**：逐值比。
                # 这里两侧都已是**解析后的 JSON 值**（字符串 / 数组），`compare_json_semantic`
                # 对非 str/dict/list 的标量会尝试 `json.loads`（它假定入参是响应文本），
                # 故用 `_json_diff` 直接递归比 —— 与它同一套类型严格口径，但接受已解析值。
                diffs = _json_diff(inner_e[attr], inner_a[attr], path)
                if diffs:
                    return False, "；".join(diffs[:6]) + ("…" if len(diffs) > 6 else "")
    return True, ""


def compare_case(case: Case, actual: str) -> Row:
    """按 `case.mode` 选择口径比一条，返回分类后的 [`Row`]。

    白名单只在**真的不符**时才生效，且 D3 还额外要求实际串以 `expect_prefix` 开头 ——
    这样白名单只能放行「已登记的那一处偏离」，吞不掉任何普通差异。
    """
    if case.untriggerable:
        return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_UNCOVERED,
                   case.note or "协议层不可触发")

    if case.expected_diff:
        # 用 `dict.get` 而不是 `[...]`：语料若写了未登记的标签，这里必须给一条
        # `不一致` 报告，而不是抛 `KeyError` 让整轮对拍崩掉（白名单不得被走私）。
        reason = EXPECTED_DIFFS.get(case.expected_diff)
        if reason is None:
            return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_MISMATCH,
                       f"白名单标签 {case.expected_diff!r} 未在 EXPECTED_DIFFS 登记")
        prefix_ok = not case.expect_prefix or actual.strip().startswith(case.expect_prefix)
        if prefix_ok:
            return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_EXPECTED, reason)
        return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_MISMATCH,
                   f"{case.expected_diff} 前缀不符（期望以 {case.expect_prefix!r} 开头）")

    if actual.strip().startswith("请求失败：未实现"):
        return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_SOFT,
                   "该命令在本实现未注册（`请求失败：未实现 …`）")

    comparator = {
        "exact": compare_exact,
        "json_semantic": compare_json_semantic,
        "set_text": compare_set_text,
        # T-501c 新增第 4 种：形态级比对（`obstaclePoints` 的随机形状只断不变量）。
        # 它需要 `case` 本体（取 `shape.size` / `shape.center`），故用 lambda 绑定。
        "shape": lambda e, a: compare_shape(case, e, a),
    }.get(case.mode)
    if comparator is None:
        return Row(case.id, case.cmd, case.mode, case.expected, actual, CAT_MISMATCH,
                   f"未知 mode {case.mode!r}（语料缺陷）")
    ok, why = _guarded_compare(case, comparator, actual)
    return Row(case.id, case.cmd, case.mode, case.expected, actual,
               CAT_CONSISTENT if ok else CAT_MISMATCH, "" if ok else why)


def _guarded_compare(case: Case, comparator: Any, actual: str) -> tuple[bool, str]:
    """在**三值退出码边界**上兜住比对原语的类型异常。

    比对原语假定「语料给文本、实测给文本」，但 `expected` 也可能被写成数字/对象
    （语料缺陷），或某条路径把**已解析值**传进只接受 `str` 的原语。这类
    `AttributeError` / `TypeError` 若逃出 `compare_case`，会穿透 `main` 的
    `except (RuntimeError, ConnectionError, OSError)` ⇒ 工具以 traceback 结束，
    退出码不再是约定的「0 全绿 / 1 有失败 / 2 环境错误」。

    因此就地折成**不一致**（附原语名与异常类型）：
    * 不吞成「通过」——`CAT_MISMATCH` 计入失败，退出码仍会是 1；
    * 不静默——`note` 写明是哪个 mode 抛的哪类异常，报告里看得到。
    **只捕这两类**：`RuntimeError` / `OSError` / `ConnectionError` 各有既定的
    环境错误处置（`main` 折退出码 2、`run_case` 折连接断开），不得在这里被改判。
    """
    try:
        return comparator(case.expected, actual)
    except (AttributeError, TypeError) as exc:
        return False, (f"比对原语 {case.mode} 抛 {type(exc).__name__}: {exc}"
                       f"（取值形态越界，已折成不一致而非向外抛）")


# --------------------------------------------------------------------------- 黄金语料
def _repo_root() -> Path:
    """仓库根（`tools/` 的上一级）：默认 exe / 语料 / 日志都相对它解析。"""
    return Path(__file__).resolve().parents[1]


def default_golden_path() -> Path:
    """默认黄金语料路径：`<repo>/tools/golden/m2_signals.json`（版本控制内，不读 `runs/`）。"""
    return _repo_root() / "tools" / "golden" / "m2_signals.json"


def load_golden(path: Path) -> Golden:
    """读黄金语料；结构异常抛 `RuntimeError`（由 `main` 折成退出码 2）。"""
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise RuntimeError(f"读不到黄金语料 {path}：{exc}") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"黄金语料不是合法 JSON：{path}（{exc}）") from exc
    if not isinstance(raw, dict) or not isinstance(raw.get("cases"), list):
        raise RuntimeError(f"黄金语料结构异常（缺 cases 数组）：{path}")
    cases = [Case.from_dict(c) for c in raw["cases"]]
    if not cases:
        raise RuntimeError(f"黄金语料为空：{path}")
    return Golden(meta=raw.get("meta") or {}, cases=cases)


def validate_golden(golden: Golden) -> list[str]:
    """语料的机器校验：**每 case 合法 + 每条命令有 case + 负例下限 + 覆盖标签 + mode 合法**。

    返回问题清单（空 = 通过）。**纯静态检查**，不起服务也能跑。

    T-416 起判据由语料自述（`meta.commands` / `meta.required_covers` /
    `meta.min_negatives` / `meta.require_success_per_command`）；缺键时退回 M2 基线常量，
    因此 M2 语料的判定结果与 T-212 基线一致（AC4）。
    """
    problems: list[str] = []
    modes = {"exact", "json_semantic", "set_text", "shape"}
    kkinds = {"success", "negative"}
    commands = golden.commands

    for case in golden.cases:
        if not case.id:
            problems.append("存在无 id 的 case")
        if case.mode not in modes:
            problems.append(f"{case.id}: mode={case.mode!r} 不合法（应为 {sorted(modes)}）")
        if case.kind not in kkinds:
            problems.append(f"{case.id}: kind={case.kind!r} 不合法（应为 {sorted(kkinds)}）")
        if case.expected_diff and case.expected_diff not in EXPECTED_DIFFS:
            problems.append(f"{case.id}: expected_diff={case.expected_diff!r} 未在 EXPECTED_DIFFS 登记")
        if not case.expected_diff and not case.untriggerable and case.expected is None:
            problems.append(f"{case.id}: 无 expected 且非白名单项（黄金值缺失）")

    # 任何语料都成立的判据：自称覆盖的命令集不许有一条没有 case（防「语料与自述脱节」）。
    for cmd in commands:
        if not any(c.cmd == cmd for c in golden.cases):
            problems.append(f"命令 {cmd} 没有任何 case（与语料 meta.commands 自述不符）")

    if golden.require_success_per_command:
        for cmd in commands:
            n = sum(1 for c in golden.cases if c.cmd == cmd and c.kind == "success")
            if n < 1:
                problems.append(f"命令 {cmd} 缺成功路径黄金项（验收 1：{len(commands)} 条各 ≥1）")

    negatives = [c for c in golden.cases if c.kind == "negative"]
    if len(negatives) < golden.min_negatives:
        problems.append(
            f"负例仅 {len(negatives)} 项 < {golden.min_negatives}（语料 meta.min_negatives）")

    covered = {tag for c in golden.cases for tag in c.covers}
    for tag in golden.required_covers:
        if tag not in covered:
            problems.append(f"负例覆盖缺 {tag!r}（语料 meta.required_covers 必备项）")

    unknown = sorted({c.cmd for c in golden.cases} - set(commands))
    if unknown:
        problems.append(f"语料含非本族命令：{unknown}（与语料 meta.commands 自述不符）")

    return problems


# --------------------------------------------------------------------------- 自检
def run_self_test(golden: Golden | None = None, log: Any = print) -> int:
    """工具内自检：比对原语的可失败性 + 黄金语料完整性（验收 1/4/5 的工具内锚点）。

    每条自检都是一个**会失败**的断言（不是恒真式）：期望值来自共识原文的串形态与
    Java `List.toString()` 语义，不是「拿实现重算一遍」。

    返回 0 = 全通过；1 = 有自检失败。
    """
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        """登记一条自检结果（`detail` 仅在该条失败时打印，便于定位）。"""
        checks.append((name, bool(ok), detail))

    # --- 验收 3 的镜像：成功串被改即判不一致 ---
    ok, _ = compare_exact("设置信号灯相位成功", "设置信号灯相位成功")
    check("exact/成功串逐字相等判一致", ok)
    ok, _ = compare_exact("设置信号灯相位成功", "设置信号灯相位成功2")
    check("exact/成功串尾加 2 判不一致（可失败性）", not ok)
    ok, _ = compare_exact("设置信号灯相位成功2", "设置信号灯相位成功", )
    check("exact/包含关系不算相等（不用子串代替）", not ok)

    # --- 验收 4：set_text 集合比 + 形态校验 ---
    ok, _ = compare_set_text("[1, 2]", "[2, 1]")
    check("set_text/顺序 [2, 1] 仍判一致（验收 4）", ok)
    ok, _ = compare_set_text("[1, 2]", "[1, 2]")
    check("set_text/同序判一致", ok)
    ok, why = compare_set_text("[1, 2]", '["1", "2"]')
    check("set_text/含引号判不一致（验收 4 形态）", not ok and "引号" in why, why)
    ok, _ = compare_set_text("[1, 2]", "[1,2]")
    check("set_text/缺空格判不一致（形态）", not ok)
    ok, _ = compare_set_text("[1, 2]", "1, 2")
    check("set_text/缺方括号判不一致（形态）", not ok)
    ok, _ = compare_set_text("[1, 2]", "[1, 2, 3]")
    check("set_text/多一个元素判不一致（集合）", not ok)
    ok, _ = compare_set_text("[1, 2]", "[]")
    check("set_text/空表判不一致（集合）", not ok)

    # --- 验收 5：json_semantic 键序/键集合/类型 ---
    ok, _ = compare_json_semantic('{"a":1,"b":2}', '{"b":2,"a":1}')
    check("json_semantic/键序打乱仍判一致（验收 5）", ok)
    ok, why = compare_json_semantic('{"a":1}', '{"a":1.0}')
    check("json_semantic/值 1→1.0 判不一致（验收 5）", not ok and "float" in why, why)
    ok, why = compare_json_semantic('{"a":1,"b":2}', '{"a":1}')
    check("json_semantic/少一个键判不一致（验收 5）", not ok and "缺键" in why, why)
    ok, why = compare_json_semantic('{"a":1}', '{"a":1,"b":2}')
    check("json_semantic/多一个键判不一致（验收 5）", not ok and "多键" in why, why)
    ok, _ = compare_json_semantic('{"a":{"b":[1,2]}}', '{"a": {"b": [1, 2]}}')
    check("json_semantic/嵌套数组键序无关判一致", ok)
    ok, _ = compare_json_semantic('{"a":[1,2]}', '{"a":[2,1]}')
    check("json_semantic/数组顺序有意义（换序判不一致）", not ok)
    ok, _ = compare_json_semantic('{"a":true}', '{"a":1}')
    check("json_semantic/bool 与 int 不混同", not ok)
    ok, why = compare_json_semantic('{"a":1}', "不是 JSON")
    check("json_semantic/非 JSON 判不一致", not ok and "不是合法 JSON" in why, why)

    # --- 白名单纪律：只有 D2/D3/M4A，未登记的标签走私即不一致 ---
    # （T-416 把这条从「只含两键」升级为「只含三键」：新增的一键是 AC6 明令登记的 M4A，
    #  仍是**精确相等**断言 ⇒ 强度不变，任何人再塞第 4 键都会红。）
    check("白名单只含 D2/D3/M4A 三键", set(EXPECTED_DIFFS) == {"D2", "D3", "M4A"},
          f"实际 {sorted(EXPECTED_DIFFS)}")
    check("每条白名单理由都非空（不得空放行）",
          all(reason.strip() for reason in EXPECTED_DIFFS.values()),
          str(sorted(k for k, v in EXPECTED_DIFFS.items() if not v.strip())))
    check("M4A 理由同时给出「累积残留」与「桶序」两条依据（AC6 明令）",
          "累积" in EXPECTED_DIFFS["M4A"] and ("桶序" in EXPECTED_DIFFS["M4A"]
                                              or "HashMap" in EXPECTED_DIFFS["M4A"]),
          EXPECTED_DIFFS["M4A"][:60])
    # T-601d1：D3 的判据从「缺必填键」推广为「原版关连接、无串可抄」（M6 的 NPE/NFE/ISE 三类
    # 都落在其中）。这条自检把「推广后的表述」钉住 —— 理由文本退回旧措辞（只说 NPE）就红，
    # 于是「D3 覆盖三类」这件事有机械证据，而不是只靠 review 读一遍。
    check("D3 理由给出「关连接」与「无串可抄」两条依据（T-601d1 推广后的判据表述）",
          "关连接" in EXPECTED_DIFFS["D3"] and "无串可抄" in EXPECTED_DIFFS["D3"],
          EXPECTED_DIFFS["D3"][:60])

    # --- 语料驱动入口（T-416 AC5）：键缺失 ⇒ 逐字退回 M2 基线；键存在 ⇒ 以语料为准 ---
    bare = Golden(meta={}, cases=[])
    check("语料无 meta.commands ⇒ 退回 M2 的 7 条命令", bare.commands == SIGNAL_COMMANDS,
          str(bare.commands))
    check("语料无 meta.required_covers ⇒ 退回 M2 的 10 个标签",
          bare.required_covers == REQUIRED_COVERS, str(bare.required_covers))
    check("语料无 meta.title ⇒ 报告抬头与 M2 基线逐字相同", bare.title == DEFAULT_TITLE,
          bare.title)
    check("语料无 meta.min_negatives / require_success_per_command ⇒ 11 / True",
          bare.min_negatives == DEFAULT_MIN_NEGATIVES and bare.require_success_per_command,
          f"{bare.min_negatives} / {bare.require_success_per_command}")
    check("语料无 meta.port / log / net ⇒ 7034 / runs/m2_parity_diff.log / 空",
          bare.port == DEFAULT_PORT
          and bare.log_path(_repo_root()).name == "m2_parity_diff.log"
          and str(bare.net_path(_repo_root())) == ".")
    driven = Golden(meta={"title": "X 族", "commands": ["cmdA"], "required_covers": ["tagA"],
                          "min_negatives": 2, "require_success_per_command": False,
                          "port": 7100, "log": "runs/x.log", "net": "tools/golden/x.xml"},
                    cases=[])
    check("meta 键存在时以语料为准（ports/log/net/commands/covers 全驱动）",
          driven.title == "X 族" and driven.commands == ("cmdA",)
          and driven.required_covers == ("tagA",) and driven.min_negatives == 2
          and not driven.require_success_per_command and driven.port == 7100
          and driven.log_path(_repo_root()).name == "x.log"
          and driven.net_path(_repo_root()).as_posix().endswith("tools/golden/x.xml"),
          f"{driven.title}/{driven.commands}/{driven.port}")
    # 驱动必须**双向**：语料少声明一条命令 ⇒ 该命令缺 case 即报错（不是「少声明就免检」）。
    starved = Golden(meta={"commands": ["cmdA", "cmdB"], "require_success_per_command": False},
                     cases=[Case(id="a", cmd="cmdA", params={}, mode="exact", kind="negative",
                                 expected="x", covers=["tagA"])])
    check("自述命令集里缺 case 的命令必须报问题（驱动不得变成免检）",
          any("cmdB" in p for p in validate_golden(starved)), str(validate_golden(starved)))

    smuggled = Case(id="x", cmd="setPhaseState", params={}, mode="exact", kind="negative",
                    expected="甲", expected_diff="D9")
    row = compare_case(smuggled, "乙")
    check("白名单未登记标签按不一致处理（不得吞差异）", row.category == CAT_MISMATCH,
          row.category)
    d3_case = Case(id="d3", cmd="setPhaseState", params={}, mode="exact", kind="negative",
                   expected=None, expected_diff="D3", expect_prefix="请求失败：")
    check("D3 前缀命中判预期不一致",
          compare_case(d3_case, "请求失败：state不是字符串类型").category == CAT_EXPECTED)
    check("D3 前缀不符仍判不一致（白名单不吞普通差异）",
          compare_case(d3_case, "设置信号灯相位状态成功2").category == CAT_MISMATCH)

    # --- T-501c：`shape` 模式（第 4 种）的五条**可失败性**自检 ---
    # 这段是本票的判据力证明：`shape` 若被写成「只要元素是数组就过」，下面五条里至少三条
    # 会红（自检本身失败）⇒ 模式无判据力这件事会被工具当场抓住，而不是靠人工 review。
    def _poly(n: int, scale: float = 5.0, angle_jitter: float = 0.0,
              radius_scale: float = 1.0) -> list[list[float]]:
        """造一个 n 顶点多边形：角度 `2πi/n + jitter`、半径 `scale·radius_scale`。

        4 位小数舍入，模拟真实响应文本（判据必须在量化后仍成立）。
        """
        out: list[list[float]] = []
        for i in range(n):
            a = 2.0 * math.pi * i / n + angle_jitter
            r = scale * radius_scale
            out.append([round(r * math.cos(a), 4), round(r * math.sin(a), 4)])
        return out

    def _wrap(points: list[list[float]]) -> dict[str, Any]:
        """把顶点串包成真实响应形态：`{"Rock_0": {"obstaclePoints": [...]}}`。"""
        return {"Rock_0": {"obstaclePoints": points}}

    shape_case = Case(id="shape", cmd="getAllObstaclesInfo",
                      params={"attributes": ["obstaclePoints"]}, mode="shape",
                      kind="success", expected=None,
                      shape={"size": 5.0, "center": [0.0, 0.0]})

    # ① 合法形态必须判一致（否则下面四条「判不一致」可能是恒红 —— 那就没有判据力）
    ok, why = compare_shape(shape_case, _wrap(_poly(8)), _wrap(_poly(8, angle_jitter=0.0)))
    check("shape/合法 8 顶点等分多边形判一致（前置：下面四条不是恒红）", ok, why)

    # ② 顶点数 5（越界下）
    ok, why = compare_shape(shape_case, _wrap(_poly(5)), _wrap(_poly(5)))
    check("shape/顶点数 5 判不一致（不在 [6,13]）", not ok and "顶点数" in why, why)

    # ③ 顶点数 14（越界上）
    ok, why = compare_shape(shape_case, _wrap(_poly(14)), _wrap(_poly(14)))
    check("shape/顶点数 14 判不一致（不在 [6,13]）", not ok and "顶点数" in why, why)

    # ④ 相邻角度差 ≠ 2π/n（前 3 个顶点人为挪位）
    jittered = _poly(8)
    jittered[2] = [round(5.0 * math.cos(2.0 * math.pi * 2 / 8 + 0.05), 4),
                   round(5.0 * math.sin(2.0 * math.pi * 2 / 8 + 0.05), 4)]
    ok, why = compare_shape(shape_case, _wrap(_poly(8)), _wrap(jittered))
    check("shape/角度不等分判不一致（相邻极角差 ≠ 2π/n）", not ok and "极角差" in why, why)

    # ⑤ 半径 0.5·size（越界下）—— 用 radius_scale 把全部顶点压到 0.5 倍半径
    ok, why = compare_shape(shape_case, _wrap(_poly(8)),
                            _wrap(_poly(8, radius_scale=0.5)))
    check("shape/半径 0.5·size 判不一致（不在 [0.7,1.3]）", not ok and "半径" in why, why)

    # ⑥ 元素是 3 元组
    triples = [[1.0, 2.0, 3.0] for _ in range(8)]
    ok, why = compare_shape(shape_case, _wrap(_poly(8)), _wrap(triples))
    check("shape/元素是 3 元组判不一致（每顶点必须 [x, y]）",
          not ok and "元素数" in why, why)

    # ⑦ 非数字分量
    bad_num = _poly(8)
    bad_num[0] = ["a", "b"]
    ok, why = compare_shape(shape_case, _wrap(_poly(8)), _wrap(bad_num))
    check("shape/分量不是数字判不一致", not ok and "不是数字" in why, why)

    # ⑧ 其它属性**不放松**：`obstacleType` 改一个字必须判不一致（shape 不得把非点属性也放松）
    def _with_type(t: str) -> dict[str, Any]:
        """带 `obstacleType` 的响应形态（用于验 shape 不放松非点属性）。"""
        return {"Rock_0": {"obstacleType": t, "obstaclePoints": _poly(8)}}

    ok, why = compare_shape(shape_case, _with_type("落石"), _with_type("落石"))
    check("shape/非点属性逐值相等时判一致", ok, why)
    ok, why = compare_shape(shape_case, _with_type("落石"), _with_type("落石2"))
    check("shape/非点属性改一个字判不一致（不得放松 obstacleType）",
          not ok and "obstacleType" in why, why)

    # ⑨ 整数 vs 浮点：`[[1,2],…]` 与 `[[1.0,2.0],…]` 在 shape 下等价（形态判据不看具体值），
    #    但 `exact`/`json_semantic` 仍严格 —— 这条只锁「shape 的判据是形态而非类型」
    ok, _ = compare_shape(shape_case, _wrap(_poly(6)), _wrap([[round(x, 4), round(y, 4)]
                                                              for x, y in _poly(6)]))
    check("shape/同构但不同旋转/半径的多边形判一致（形态口径，非逐位）", ok)

    # ⑩ `shape` 模式在语料校验器里合法（AC4 的 mode 白名单）
    shape_golden = Golden(meta={"commands": ["getAllObstaclesInfo"],
                                "require_success_per_command": False,
                                "min_negatives": 0},
                          cases=[shape_case])
    check("shape 在 validate_golden 的 mode 白名单内",
          not [p for p in validate_golden(shape_golden) if "mode=" in p],
          "；".join(validate_golden(shape_golden)))

    # ⑪⑫ 内层**不是对象**的分支（T-03 修掉的两条假红/逃逸路径）——
    #    这两条自检是「已解析标量不得再当 JSON 文本解析」的机械锚点：
    #    * ⑪ 同值字符串：修前回落 `compare_json_semantic` ⇒ 把 `"落石"` 再 `json.loads`
    #      一次 ⇒ 两侧同值被判「不是合法 JSON」（**假红**，与真差异无法区分）；
    #    * ⑫ 同值浮点：修前同一路 `value.strip()` ⇒ `AttributeError`，而 `main` 只捕
    #      `(RuntimeError, ConnectionError, OSError)` ⇒ 异常逃出、三值退出码契约被破。
    #    两者都是 `compare_shape` 的**直接**判据（不经 socket），故可在此纯函数自检。
    #    **每条都双向断言**（同值判一致 + 异值判不一致）：只断「同值判一致」的话，分支被改成
    #    「恒判一致」（`_json_diff` 恒返回空表）也照样绿 —— 那样的自检没有判据力。
    ok_same, why_same = compare_shape(shape_case, {"Rock_0": "落石"}, {"Rock_0": "落石"})
    ok_diff, _ = compare_shape(shape_case, {"Rock_0": "落石"}, {"Rock_0": "落石2"})
    check("shape/内层同值字符串判一致、异值判不一致（已解析标量不得再当 JSON 文本解析）",
          ok_same and not ok_diff, why_same or "异值被判一致（判据被放松成恒绿）")

    escaped = ""
    try:
        ok_same, why_same = compare_shape(shape_case, {"Rock_0": 5.0}, {"Rock_0": 5.0})
        ok_diff, _ = compare_shape(shape_case, {"Rock_0": 5.0}, {"Rock_0": 6.0})
    except Exception as exc:  # noqa: BLE001 - 自检要**观测**异常是否逃逸，不是吞掉
        ok_same = ok_diff = False
        why_same, escaped = "", f"{type(exc).__name__}: {exc}"
    check("shape/内层同值浮点判一致、异值判不一致且全程不抛异常（AttributeError 不得逃出）",
          ok_same and not ok_diff and not escaped,
          escaped or why_same or "异值被判一致（判据被放松成恒绿）")

    # --- 回归断言：前置复位失败必须是 `不一致`，不得降级成「未覆盖」 ---
    # （防复发：本工具首版把复位失败归 `未覆盖`，于是「成功串被改」只让 37 项全变
    #   `未覆盖` 而退出码仍是 0 —— 验收 3 的可失败性自检当场抓出，此处锁定。）
    class _FakeSocket:
        """替身客户端：复位命令返回被篡改的串，观测命令返回任意值。"""

        def call(self, function: str, params: dict[str, Any] | None = None) -> str:
            """复位命令返回被篡改的串，其余命令返回任意观测量。"""
            if function == "setCurrentPhaseId":
                return "设置信号灯相位成功2"     # 篡改后的复位串
            return "任意观测值"

        def close(self) -> None:
            """替身无连接可关。"""

    probe_run = ParityRun(_FakeSocket(),  # type: ignore[arg-type]
                          Golden(meta={"reset": [
                              {"cmd": "setCurrentPhaseId",
                               "params": {"trafficLightId": 1, "phaseId": 1},
                               "expected": "设置信号灯相位成功"},
                          ]}, cases=[]),
                          Path(os.devnull), quiet=True)
    probe_run.run_case(Case(id="probe", cmd="getTrafficLightIdList", params={},
                            mode="set_text", kind="success", expected="[1, 2]"))
    probe_run.lines.clear()
    reset_rows = [r for r in probe_run.rows if r.case_id == "<reset>"]
    check("复位失败登记为不一致（不是未覆盖，防静默放行）",
          bool(reset_rows) and reset_rows[0].category == CAT_MISMATCH,
          f"{[(r.case_id, r.category) for r in probe_run.rows]}")
    check("复位失败使整轮判失败（退出码将非 0）",
          any(not r.ok for r in probe_run.rows),
          f"{[(r.case_id, r.category) for r in probe_run.rows]}")
    check("`本实现未实现` 计入失败分类（不容忍命令回归）", CAT_SOFT in FAIL_CATEGORIES,
          str(FAIL_CATEGORIES))

    # --- 黄金语料完整性（验收 1） ---
    if golden is not None:
        problems = validate_golden(golden)
        check("黄金语料完整性校验通过（验收 1）", not problems, "；".join(problems[:4]))

    failed = [c for c in checks if not c[1]]
    log("【工具内自检】")
    for name, ok_, detail in checks:
        flag = "PASS" if ok_ else "FAIL"
        log(f"  {flag}  {name}" + (f"  ← {detail}" if detail and not ok_ else ""))
    log(f"  自检 {len(checks) - len(failed)}/{len(checks)} 通过")
    return EXIT_OK if not failed else EXIT_FAILED


# --------------------------------------------------------------------------- 服务端
class ProtoSocket:
    """一请求一响应文本客户端（单行 JSON + `\\n` 分帧，按需累积到换行）。

    自带实现（不依赖其它工具的内部实现），也不假设一次 `recv` 能拿到整条响应。
    """

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT,
                 timeout: float = 60.0) -> None:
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
            chunk = self._sock.recv(65536)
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
    """逐 case 重放命令序列并记账（复位 → setup → 观测 → 比对）。"""

    def __init__(self, client: ProtoSocket, golden: Golden, log_path: Path,
                 quiet: bool = False) -> None:
        self._c = client
        self._golden = golden
        self.log_path = log_path
        self.rows: list[Row] = []
        self.lines: list[str] = []
        #: 复位失败只登记一行（否则 37 个 case 各报一遍会淹没真正的问题）
        self._reset_reported = False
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

    def prepare(self) -> str:
        """起仿真并做就绪探测（`开始仿真失败：null` 是原版首启缺陷，本实现不应出现）。"""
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
        return resp

    def reset_state(self) -> list[str]:
        """重放 `meta.reset`（回到 XML 构型），返回失败描述列表（空 = 全部成功）。

        **复位失败是硬失败，不是「未覆盖」**：复位串本身也是黄金值（实测），
        复位不成功意味着后续每一项观测都不可信 —— 若把它降级成「未覆盖」，
        就等于用「无法验证」静默放行（验收 3 的可失败性自检专门抓这一类）。
        """
        failures: list[str] = []
        for step in self._golden.reset:
            got = self.call(step["cmd"], step.get("params") or {})
            want = step.get("expected")
            if want is not None and got.strip() != str(want).strip():
                failures.append(f"{step['cmd']}: 期望 {want!r} 实际 {got!r}")
        return failures

    def run_case(self, case: Case) -> Row:
        """复位 → setup → 发观测命令 → 比对（复位消除 `currentPhaseId` 的时序抖动）。

        前置（复位/setup）失败时**仍继续发观测命令**：这样除了前置失败本身，
        还能拿到该 case 的直接观测，报告里两条证据都在。
        """
        if case.untriggerable:
            row = compare_case(case, "")
            self.rows.append(row)
            self.note(f"  UNCOV {case.id:<34} {case.cmd:<32} 协议层不可触发")
            return row

        reset_failures = self.reset_state()
        if reset_failures:
            # 每次 run 只登记一条（37 个 case 各报一遍会淹没真正的问题）
            if not self._reset_reported:
                self._reset_reported = True
                detail = "；".join(reset_failures[:3])
                self.rows.append(Row(
                    "<reset>", "meta.reset", "exact", "（复位序列）", detail, CAT_MISMATCH,
                    f"前置复位失败，后续观测不可信：{detail}",
                ))
                self.note(f"  FAIL  <reset>                            meta.reset                      {detail}")

        for step in case.setup:
            got = self.call(step["cmd"], step.get("params") or {})
            if "成功" not in got:
                self.note(f"    [setup!] {step['cmd']} -> {got!r}")

        try:
            actual = self.call(case.cmd, case.params)
        except ConnectionError as exc:
            # 本实现的契约是**永不主动关连接**（共识 §10-D3 明令「不 panic、不断连接」），
            # 故连接断开一律计 `不一致`（黄金值那边永远是一条文本，不是 EOF）。
            row = Row(case.id, case.cmd, case.mode, case.expected, "",
                      CAT_MISMATCH, f"服务端关闭了连接（本实现契约要求不断连接）：{exc}")
            self.rows.append(row)
            self.note(f"  FAIL  {case.id:<34} {case.cmd:<32} 连接断开：{exc}")
            return row

        row = compare_case(case, actual)
        self.rows.append(row)
        flag = {CAT_CONSISTENT: "PASS", CAT_EXPECTED: "EXPD", CAT_TOLERANCE: "TOL",
                CAT_MISMATCH: "FAIL", CAT_SOFT: "SOFT", CAT_UNCOVERED: "UNCOV"}[row.category]
        self.note(f"  {flag}  {case.id:<34} {case.cmd:<32} {_clip(actual)}")
        if row.category == CAT_MISMATCH and row.note:
            self.note(f"        ← {row.note}")
        return row

    def run_all(self) -> None:
        """跑全部 case（按语料顺序；顺序本身不影响结果，因为每项都先复位）。"""
        for case in self._golden.cases:
            self.run_case(case)

    # ----------------------------------------------------------------- 报告
    @staticmethod
    def summary(rows: Iterable[Row]) -> dict[str, int]:
        """按分类统计条数（6 桶全给，缺项记 0）。"""
        out = {cat: 0 for cat in CATEGORY_ORDER}
        for row in rows:
            out[row.category] = out.get(row.category, 0) + 1
        return out

    def report(self) -> int:
        """打印逐条表与结论、落日志，返回退出码（0 全绿 / 1 有不一致）。"""
        counts = self.summary(self.rows)
        self.note()
        self.note("【按命令统计】")
        for cmd in self._golden.commands:
            sub = [r for r in self.rows if r.cmd == cmd]
            c = self.summary(sub)
            self.note(
                f"  {cmd:<32} 一致={c[CAT_CONSISTENT]:<3} 不一致={c[CAT_MISMATCH]:<3}"
                f" 预期不一致={c[CAT_EXPECTED]:<3} 本实现未实现={c[CAT_SOFT]:<3}"
                f" 未覆盖={c[CAT_UNCOVERED]:<3}"
            )
        loud = [r for r in self.rows if not r.ok]
        self.note()
        self.note("【判失败明细（不一致 / 本实现未实现）】")
        mismatched = loud
        if not mismatched:
            self.note("  （无）")
        for row in mismatched:
            self.note(f"  [{row.category}] {row.case_id} ({row.cmd} / {row.mode})")
            self.note(f"      黄金值={_clip(_fmt(row.expected))}")
            self.note(f"      实际值={_clip(_fmt(row.actual))}")
            if row.note:
                self.note(f"      原因：{row.note}")
        uncovered = [r for r in self.rows if r.category == CAT_UNCOVERED]
        if uncovered:
            self.note()
            self.note("【未覆盖项（语料显式标 untriggerable，不计失败）】")
            for row in uncovered:
                self.note(f"  [{row.category}] {row.case_id}：{row.note or '—'}")
        self.note()
        self.note("【总计】")
        for cat in CATEGORY_ORDER:
            self.note(f"  {cat}: {counts[cat]}")
        self.note(f"  比对项合计: {len(self.rows)}")
        if counts[CAT_TOLERANCE]:
            self.note(f"  注：本族全为整数，`{CAT_TOLERANCE}` 桶按设计恒 0")
        self.note("ALL GREEN" if not mismatched else f"FAILED {len(mismatched)}")
        self.write_log()
        return EXIT_OK if not mismatched else EXIT_FAILED

    def write_log(self) -> None:
        """把整段输出落日志（失败也落，便于定位）。"""
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


def _clip(text: str, limit: int = 88) -> str:
    """把过长的文本压成一行，便于表格对齐。"""
    flat = text.replace("\n", "\\n")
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
        description="M2 信号族 7 条命令的黄金响应对拍（真 socket，自起自停）。",
        epilog="退出码：0 全一致 / 1 有不一致 / 2 环境或启动失败。",
    )
    ap.add_argument("--golden", default="",
                    help="黄金语料路径（默认 <repo>/tools/golden/m2_signals.json）")
    ap.add_argument(
        "--orig-dir", default="",
        help="（可选，M1 遗留口径）原版黄金响应目录，例如 tools/golden/m1_cmds；"
             "**默认不使用**，本族黄金值在 --golden 指向的版本控制文件里",
    )
    ap.add_argument("--net", default="",
                    help="路网 XML（默认取黄金语料 meta.net，保证两侧同一份）")
    ap.add_argument("--port", type=_port_arg, default=None,
                    help=f"服务端口（默认取黄金语料 meta.port，缺省 {DEFAULT_PORT}；"
                         "避开 proto_smoke 的 7033 等）")
    ap.add_argument("--dt", type=float, default=0.0,
                    help="仿真步长（默认取黄金语料 meta.step，缺省 0.1）")
    ap.add_argument("--exe", default="",
                    help="服务端可执行文件（默认 <repo>/target/release/liikesim-rs.exe）")
    ap.add_argument("--log", default="", help="日志路径（默认 <repo>/runs/m2_parity_diff.log）")
    ap.add_argument("--attach", action="store_true",
                    help="连一个已在跑的本实现（不负责起停、不复核端口释放）")
    ap.add_argument("--self-test", action="store_true",
                    help="只跑工具内自检（不起服务、不依赖 exe）")
    ap.add_argument("--keep-port", action="store_true",
                    help="调试用：结束时**不**杀服务进程（打印 PID）")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """入口：自检 → 读语料 → 起服务 → 逐 case 对拍 → 收尾（杀进程 + 端口复核）→ 退出码。"""
    args = _parse_args(argv)
    root = _repo_root()
    golden_path = Path(args.golden) if args.golden else default_golden_path()

    try:
        golden = load_golden(golden_path)
    except RuntimeError as exc:
        print(f"[env] {exc}", file=sys.stderr)
        return EXIT_ENV

    print("=" * 78)
    # 抬头由语料自述（`meta.title`）；M2 语料没有该键 ⇒ 打印的仍是 M2 基线原文
    print(golden.title)
    print(f"golden={golden_path}")
    print("=" * 78)

    # 自检默认执行（验收 4/5 的「工具内自检」落点），亦可 --self-test 单独跑
    self_rc = run_self_test(golden)
    if self_rc != EXIT_OK:
        print("[env] 工具内自检失败，放弃对拍（避免用坏口径判平价）", file=sys.stderr)
        return EXIT_ENV
    if args.self_test:
        print("[exit] 0（仅自检）")
        return EXIT_OK

    problems = validate_golden(golden)
    if problems:
        print("[env] 黄金语料不完整（语料自述的判据）：", file=sys.stderr)
        for p in problems:
            print(f"      {p}", file=sys.stderr)
        return EXIT_ENV

    exe = Path(args.exe) if args.exe else root / "target" / "release" / "liikesim-rs.exe"
    net = Path(args.net) if args.net else golden.net_path(root)
    dt = args.dt if args.dt > 0 else float(golden.meta.get("step") or 0.1)
    port = args.port if args.port is not None else golden.port
    log_path = Path(args.log) if args.log else golden.log_path(root)
    server_log = log_path.with_name(f"{log_path.stem}_server{log_path.suffix}")

    if not args.attach:
        if not exe.exists():
            print(f"[env] 找不到服务端可执行文件：{exe}\n"
                  f"      先 cargo build --release，或用 --exe 指定。", file=sys.stderr)
            return EXIT_ENV
        if not net or not str(net) or not net.exists():
            print(f"[env] 找不到路网文件：{net}（可用 --net 指定）", file=sys.stderr)
            return EXIT_ENV
        busy = _port_report(port)
        if busy:
            print(f"[env] 端口 {port} 已被占用（换 --port，或先停掉占用进程）：", file=sys.stderr)
            for line in busy:
                print(f"      {line}", file=sys.stderr)
            return EXIT_ENV

    print(f"net={net}")
    print(f"exe={exe}")
    print(f"port={port}  dt={dt}  log={log_path}")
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
            client = _connect(port)
        else:
            sink = open(server_log, "w", encoding="utf-8")  # noqa: SIM115 - 跨整个 run 生命周期
            proc = _start_server(exe, net, port, dt, sink)
            client = _connect(port)
        run = ParityRun(client, golden, log_path)
        run.prepare()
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
            released, busy_lines = _wait_port_free(port)
            print(f"[cleanup] taskkill /F /T /PID {proc.pid if proc else '?'} 已执行；"
                  f"netstat 复核本地端口 {port}：{'已释放' if released else '仍被占用'}")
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
