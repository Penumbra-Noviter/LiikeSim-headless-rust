#!/usr/bin/env python
"""orig_cmd_probe.py —— 对**原版** LiikeSim socket 发 M1 的 23 条车辆命令，把黄金响应逐命令落盘。

为什么需要这个工具
------------------
M1 的 6 条关键假设（A1 前推点恒 `[]` / A2 `targetLaneIdList` 恒 `[]` / A6 x/y 吸附 /
A7 `routeEdgeId` 语义 / A8 VSL 复原 `maxSpeed` / A9 受控只维持一步）只能靠**真跑原版**钉成事实。
本工具把「同一批命令」打成一份**可复跑的脚本**，原版侧执行后逐命令写
`tools/golden/m1_cmds/<命令>.json`（请求参数 + 原始响应 + 立刻回读的属性 + 检查项结论；
**受版本控制**，环境重建后对拍仍可复跑）；
`tools/m1_parity_diff.py` 用**同一份脚本**在 we 侧执行并逐字段 diff。

协议与坑（全部来自 `.scratch/parity-m1/spike-orig-online.md` 末段操作规程）
--------------------------------------------------------------------------
1. jar 刚起来时**第一次 `start` 必失败**（`开启仿真失败：null`），重试才成功；不做 warm-up 会导致
   车型表没载入（`未识别车辆类型：3`）。本工具每次 `start` 都重试。
2. **每次 `simulationStep` 之后用 `getEdgeIdList` 做哨兵**：返回 `[]` ⇒ 原版换道 NPE 导致整场景
   重置 ⇒ 该段作废、重新 `start`。`Ctx.step()` 内置这条哨兵，触发即抛 `SceneReset`。
3. 断言一律「命令 → 同 tick 立刻回读」；跨 step 语义（A9 一步语义、A8 VSL、冻结）单独成段并每步查哨兵。
4. **不调用 `getRsuReceivedBsms`**（原版 NPE 直接关连接）；**不发缺必填键的命令**（同样关连接）。
   RSU id 走常量 `RSU_1`（来自路网 XML）。

输出契约（给 `m1_parity_diff.py` 与证据用）
-------------------------------------------
每个 `<命令>.json`：

    {"schema": 1, "side": "orig", "command": "...",
     "calls":   [{"function","params","raw","vehicle"}],
     "checks":  {"<check_id>": {"kind","value","tol","soft","expected_diff","note"}},
     "notes":   ["..."]}

`checks` 是**跨实现可比量的唯一载体**：`kind` 决定比较方式（`text` 逐字 / `num` 容差 /
`int` / `json` / `set` / `bool` / `skip`），`soft=True` 表示动态量（轨迹相关，差异只记录不判失败），
`expected_diff=True` 表示**已记已知差异**（差异记录为「预期不一致」，不算失败）。

用法：
    python tools/orig_cmd_probe.py                      # 默认参数即本机环境，起 jar → 采集 → 收尾杀 java
    python tools/orig_cmd_probe.py --attach --port 7000  # 连一个已在跑的原版（不负责起停）
    python tools/orig_cmd_probe.py --out tools/golden/m1_cmds --warmup 140

退出码：0 = 全部命令采集成功；3 = 原版不可用（降级路径，写 `UNAVAILABLE.log` + `ASSUMPTIONS_PENDING.md`）；
1 = 采集过程出现未预期异常。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from typing import Any, Callable, Iterable, Sequence

from _spawn import no_window
from orig_socket_traj import SocketSim

__all__ = [
    "ATTRS22",
    "STAT_ATTRS",
    "START_PARAMS",
    "DEFAULT_JAVA",
    "DEFAULT_JAR",
    "DEFAULT_NET",
    "DEFAULT_PORT",
    "DEFAULT_OUT",
    "SceneReset",
    "SceneUnavailable",
    "Ctx",
    "CmdFile",
    "SocketSim",
    "run_script",
    "launch_orig",
    "stop_proc",
    "write_docs",
    "main",
]

# --------------------------------------------------------------------------- 环境常量（本机事实）
DEFAULT_JAVA = r"D:\Desktop\ai-course\jre\bin\java.exe"
DEFAULT_JAR = r"D:\Desktop\ai-course\simapp-socket.jar"
DEFAULT_NET = (
    r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"
)
DEFAULT_PORT = 7000
DEFAULT_OUT = os.path.join("tools", "golden", "m1_cmds")
"""黄金响应默认落点：受版本控制的 `tools/golden/`（与 M2 语料同域），不在 `.gitignore` 的 `/runs` 域内。

**唯一默认路径源**：`tools/m1_parity_diff.py` 的 `--orig` 默认值直接 `from orig_cmd_probe import DEFAULT_OUT`，
因此改这里两端同时生效，不得在别处复制第二份路径字面量。
"""
PROBE_STEP = 0.1
DEFAULT_WARMUP = 200
RSU_ID = "RSU_1"
"""RSU id 走常量：`getRsuReceivedBsms` 会 NPE 关连接，不能用它探 id（spike §0.3）。"""

ATTRS22: list[str] = [
    "speed", "lastSpeed", "acceleration", "isTransfer", "edgeId", "laneId", "position",
    "lateralOffset", "xCoordinate", "yCoordinate", "zCoordinate", "angle", "routeEdgeId",
    "nextEdgeId", "targetLaneIdList", "distance", "length", "width", "maxSpeed", "maxAccel",
    "maxDecel", "vehicleType",
]
"""22 属性（名称照抄原版 getter；共识 §1.4）。"""

STAT_ATTRS: list[str] = [
    "edgeTravelTime", "edgeEntranceTime", "edgeAverageSpeed", "edgeAverageAcceleration",
]
"""`getAllVehiclesStatistics` 的 4 个属性（共识 §1.5）。"""

START_PARAMS: dict[str, Any] = {
    "roadNetworkXmlFilePath": DEFAULT_NET,
    "signalTimingXmlFilePath": "",
    "timeStep": PROBE_STEP,
}
"""`start` 的必填键：缺 `roadNetworkXmlFilePath` 会让原版 NPE 关连接。"""

#: 属性比较口径：结构量（跨实现必须逐值相等）vs 动态量（轨迹相关，只做不变式 + 记录）。
STATIC_ATTRS: tuple[str, ...] = (
    "edgeId", "isTransfer", "routeEdgeId", "nextEdgeId", "targetLaneIdList",
    "length", "width", "maxAccel", "maxDecel", "maxSpeed", "vehicleType",
    "zCoordinate", "lateralOffset",
)
INT_ATTRS: tuple[str, ...] = ("edgeId", "isTransfer", "routeEdgeId", "nextEdgeId")
#: 动态整数属性：`laneId` 由换道决定（轨迹相关），但比较口径是整数。
SOFT_INT_ATTRS: tuple[str, ...] = ("laneId",)
DYN_ATTRS: tuple[str, ...] = (
    "speed", "lastSpeed", "acceleration", "position", "xCoordinate", "yCoordinate",
    "angle", "distance",
)


# --------------------------------------------------------------------------- 小工具
def _to_float(text: str) -> float | None:
    """把原版/本实现的 Float 文本转成 float；不可解析返回 None（不抛）。"""
    try:
        return float(text.strip())
    except (TypeError, ValueError):
        return None


def _parse_list_text(text: str) -> list[str]:
    """解析 Java `ArrayList.toString()` 文本（`[a, b]`、`[]`、`[[1.0, 2.0, 0.0]]`）。

    优先 `json.loads`（原版数字文本通常是合法 JSON），失败则退回括号切分 + 宽松浮点解析。
    """
    body = text.strip()
    try:
        val = json.loads(body)
    except json.JSONDecodeError:
        val = None  # 不是合法 JSON（如 Java 的 `1.0E-4` 形态）⇒ 回退到括号切分
    if isinstance(val, list):
        return [str(x) for x in val]
    inner = body.strip("[]").strip()
    if not inner:
        return []
    return [p.strip() for p in inner.split(",")]


def _parse_points_text(text: str) -> list[list[float]]:
    """解析 `[[x, y, z], ...]` 嵌套 List 文本；不可解析返回 `[]`。"""
    body = text.strip()
    if body in ("", "[]", "null"):
        return []
    try:
        val = json.loads(body)
    except json.JSONDecodeError:
        val = None
    if isinstance(val, list) and all(isinstance(p, list) for p in val):
        return [[float(c) for c in p] for p in val]
    rows: list[list[float]] = []
    for row in re.findall(r"\[([^\[\]]*)\]", body):
        parts = [p.strip() for p in row.split(",") if p.strip()]
        try:
            rows.append([float(p) for p in parts])
        except ValueError:
            return []
    return rows


def _is_transfer(attrs: dict[str, Any]) -> bool:
    """`isTransfer` 是 Integer 0/1（不是 bool）。"""
    try:
        return int(attrs.get("isTransfer", 0) or 0) == 1
    except (TypeError, ValueError):
        return False


def _num(attrs: dict[str, Any], key: str) -> float | None:
    """从属性快照里取浮点（缺失/不可解析 → None）。"""
    val = attrs.get(key)
    if isinstance(val, bool) or val is None:
        return None
    if isinstance(val, (int, float)):
        return float(val)
    return _to_float(str(val))


def _int(attrs: dict[str, Any], key: str) -> int | None:
    """从属性快照里取整数（缺失/不可解析 → None）。"""
    val = attrs.get(key)
    if isinstance(val, bool) or val is None:
        return None
    try:
        return int(val)
    except (TypeError, ValueError):
        return None


# --------------------------------------------------------------------------- 异常
class SceneReset(RuntimeError):
    """原版换道 NPE 引发的整场景重置（`getEdgeIdList → []`）：本段作废、需重新 `start`。"""


class SceneUnavailable(RuntimeError):
    """原版/本实现不可用（起不来、端口不通、`start` 连续失败）：走降级路径。"""


# --------------------------------------------------------------------------- 文档对象
class CmdFile:
    """一个命令的黄金响应文档（每个命令一份 `<命令>.json`）。"""

    def __init__(self, ctx: "Ctx", name: str) -> None:
        self.ctx = ctx
        self.name = name
        self.doc: dict[str, Any] = {
            "schema": 1,
            "side": ctx.side,
            "command": name,
            "calls": [],
            "checks": {},
            "notes": [],
        }

    # --- 记录 ---------------------------------------------------------------
    def call(
        self,
        function: str,
        params: dict[str, Any] | None = None,
        vehicle: str | None = None,
    ) -> str:
        """发一条请求并把「请求 + 原始响应」记进本文件，返回原始响应串。"""
        raw = self.ctx.call(function, params)
        self.doc["calls"].append(
            {"function": function, "params": params or {}, "raw": raw, "vehicle": vehicle}
        )
        return raw

    def jcall(
        self,
        function: str,
        params: dict[str, Any] | None = None,
        vehicle: str | None = None,
    ) -> Any:
        """同 [`CmdFile.call`]，但把响应解析成 JSON（解析失败返回 `{"__raw__": …}`）。"""
        raw = self.call(function, params, vehicle)
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return {"__raw__": raw}

    def note(self, text: str) -> None:
        """记一条自由文本（人工可读，不参与 diff）。"""
        self.doc["notes"].append(text)

    def check(
        self,
        check_id: str,
        kind: str,
        value: Any,
        *,
        tol: float | None = None,
        soft: bool = False,
        expected_diff: bool = False,
        note: str = "",
    ) -> None:
        """登记一条**跨实现可比量**。

        `kind`：`text` 逐字 / `num` 容差 `tol`（默认 1e-3）/ `int` / `json` / `set` / `bool` / `skip`。
        `soft=True`：动态量（轨迹相关），差异只记录不判失败。
        `expected_diff=True`：已记已知差异，差异记为「预期不一致」，不计入失败。
        """
        if check_id in self.doc["checks"]:
            raise ValueError(f"重复的 check id：{self.name}.{check_id}")
        self.doc["checks"][check_id] = {
            "kind": kind,
            "value": value,
            "tol": tol,
            "soft": soft,
            "expected_diff": expected_diff,
            "note": note,
        }

    def skip(self, check_id: str, reason: str) -> None:
        """登记一条**未能取得值**的检查（角色缺货 / 场景重置），由 diff 归入「原版未确认」。"""
        self.check(check_id, "skip", None, note=reason)


# --------------------------------------------------------------------------- 执行上下文
class Ctx:
    """一次「脚本执行」的上下文：协议客户端 + 文档容器 + 哨兵计数。"""

    def __init__(
        self,
        side: str,
        sim: SocketSim,
        start_params: dict[str, Any],
        log: Callable[[str], None] = print,
        warmup: int = DEFAULT_WARMUP,
    ) -> None:
        self.side = side
        self.sim = sim
        self.start_params = start_params
        self.log = log
        self.warmup = warmup
        self.docs: dict[str, dict[str, Any]] = {}
        self.sentinel_resets = 0
        self.steps_total = 0

    # --- 原始调用 -----------------------------------------------------------
    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条请求，返回原始响应串（不记录进任何文档）。"""
        return self.sim.call(function, params)

    def jcall(self, function: str, params: dict[str, Any] | None = None) -> Any:
        """发一条请求并解析 JSON（解析失败返回 `{"__raw__": …}`）。"""
        raw = self.call(function, params)
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return {"__raw__": raw}

    # --- 文档 ---------------------------------------------------------------
    def cmd_file(self, name: str) -> CmdFile:
        """取（或新建）一个命令文档对象。"""
        if name not in self.docs:
            self.docs[name] = CmdFile(self, name).doc
        return _FileProxy(self, name)

    def drop(self, names: Iterable[str]) -> None:
        """丢弃若干命令文档（phase 重跑时清掉上一次的部分结果）。"""
        for n in names:
            self.docs.pop(n, None)

    def mark_sentinel(self, names: Iterable[str]) -> None:
        """把**当时的哨兵状态**（`getEdgeIdList` 原文）记进本 phase 的每个命令文档。"""
        raw = self.call("getEdgeIdList").strip()
        info = {"edges": raw, "ok": raw not in ("[]", "", "null")}
        for n in names:
            if n in self.docs:
                self.docs[n]["sentinel"] = info

    # --- 场景 ---------------------------------------------------------------
    def sentinel(self) -> bool:
        """`getEdgeIdList` 哨兵：`True` = 路网表仍在（未发生整场景重置）。"""
        text = self.call("getEdgeIdList").strip()
        return text not in ("[]", "", "null")

    def step(self, n: int = 1) -> None:
        """推进 `n` 步，每步后查哨兵；检测到重置即抛 [`SceneReset`]。"""
        for _ in range(n):
            self.call("simulationStep")
            self.steps_total += 1
            if not self.sentinel():
                self.sentinel_resets += 1
                raise SceneReset("getEdgeIdList 返回 []：原版换道 NPE 整场景重置")

    def try_step(self, n: int = 1) -> bool:
        """同 [`Ctx.step`]，但把 [`SceneReset`] 转成返回值 `False`（供 phase 优雅降级成 skip）。"""
        try:
            self.step(n)
            return True
        except SceneReset:
            return False

    def describe(self, snap: dict[str, dict[str, Any]]) -> str:
        """角色缺货时的现场摘要（进 skip 的 reason，供人工判断）。"""
        if not snap:
            return "快照为空"
        parts = []
        for vid in sorted(snap)[:6]:
            a = snap[vid]
            parts.append(
                f"{vid}(e{_int(a, 'edgeId')}/l{_int(a, 'laneId')}/p{_num(a, 'position')}"
                f"/t{_int(a, 'isTransfer')})"
            )
        return f"在网 {len(snap)} 辆：" + " ".join(parts)

    def reset_scene(self, warmup: int | None = None) -> None:
        """`start`（失败重试）→ warm-up 若干步 → 校验有车；失败抛 [`SceneUnavailable`]。"""
        last = ""
        for attempt in range(1, 5):
            last = self.call("start", self.start_params)
            self.log(f"    start#{attempt} -> {last!r}")
            if "成功" in last:
                break
            time.sleep(1.5)
        else:
            raise SceneUnavailable(f"start 连续失败，最后一次={last!r}")
        self.step(self.warmup if warmup is None else warmup)
        self.log(f"    哨兵 getEdgeIdList -> {self.call('getEdgeIdList').strip()}")
        snap = self.snap(["edgeId", "isTransfer", "position"])
        if not snap:
            raise SceneUnavailable("warm-up 后仍在网车辆为空")

    # --- 快照与角色 ---------------------------------------------------------
    def snap(self, attrs: Sequence[str] | None = None) -> dict[str, dict[str, Any]]:
        """`getAllVehiclesInfo` 快照：`{vehicleId: {attr: value}}`（角色解析 + 回读共用）。"""
        val = self.jcall("getAllVehiclesInfo", {"attributes": list(attrs or ATTRS22)})
        return {k: v for k, v in val.items() if isinstance(v, dict)} if isinstance(val, dict) else {}

    def pick(
        self,
        snap: dict[str, dict[str, Any]],
        *,
        edge: int | Sequence[int] | None = None,
        lane: int | None = None,
        min_pos: float = 20.0,
        id_prefix: str | None = None,
        natural: bool = True,
        exclude: Sequence[str] = (),
    ) -> str | None:
        """按**语义角色**挑一辆车（id 升序，跨实现可复现的确定性选择）。

        `edge` 限定所在路段；`lane` 限定所在车道（车道的左右关系决定车道距离的符号，
        必须钉住才能跨会话比较）；`min_pos` 要求 `position >`；`id_prefix` 限定 id 前缀
        （`1_` = 从路段 1 进入的车型实例组）；`natural=True` 排除连接器相位（`isTransfer=1`），
        因为 transfer 期的 `position` 是连接器进度、`x/y` 与 `angle` 不可比。
        """
        edges = {edge} if isinstance(edge, int) else (set(edge) if edge is not None else None)
        for vid in sorted(snap):
            if vid in exclude:
                continue
            a = snap[vid]
            if id_prefix is not None and not vid.startswith(id_prefix):
                continue
            if natural and _is_transfer(a):
                continue
            if edges is not None and _int(a, "edgeId") not in edges:
                continue
            if lane is not None and _int(a, "laneId") != lane:
                continue
            pos = _num(a, "position")
            if pos is None or pos <= min_pos:
                continue
            return vid
        return None

    def pick_many(
        self,
        snap: dict[str, dict[str, Any]],
        n: int,
        **kw: Any,
    ) -> list[str]:
        """按同一角色条件挑 `n` 辆互不相同的车；不足则返回已挑到的部分。"""
        out: list[str] = []
        exclude = list(kw.pop("exclude", ()))
        for _ in range(n):
            vid = self.pick(snap, exclude=[*exclude, *out], **kw)
            if vid is None:
                break
            out.append(vid)
        return out

    def await_pick(
        self,
        tries: int = 6,
        steps: int = 20,
        **kw: Any,
    ) -> tuple[str | None, dict[str, dict[str, Any]]]:
        """等到角色出现：反复「快照 → 匹配 → 再推进 `steps` 步」，返回 `(id, 最后一次快照)`。

        自然交通在某个时刻可能刚好没有符合条件的车（例如整段路上没有 pos>50 的车），
        直接判「角色缺货」会浪费一次采集；这里递进若干次，仍没有才返回 `None`。
        """
        snap = self.snap()
        for _ in range(tries):
            vid = self.pick(snap, **kw)
            if vid is not None:
                return vid, snap
            if not self.try_step(steps):
                raise SceneReset("等待角色期间发生整场景重置")
            snap = self.snap()
        return None, snap

    def await_pick_many(
        self,
        n: int,
        tries: int = 6,
        steps: int = 20,
        **kw: Any,
    ) -> tuple[list[str], dict[str, dict[str, Any]]]:
        """同 [`Ctx.await_pick`]，但要 `n` 辆互不相同的车。"""
        snap = self.snap()
        for _ in range(tries):
            got = self.pick_many(snap, n, **kw)
            if len(got) >= n:
                return got, snap
            if not self.try_step(steps):
                raise SceneReset("等待角色期间发生整场景重置")
            snap = self.snap()
        return self.pick_many(snap, n, **kw), snap


class _FileProxy(CmdFile):
    """`Ctx.cmd_file` 的轻量代理：共用同一份 doc，避免调用方持有过期对象。"""

    def __init__(self, ctx: Ctx, name: str) -> None:
        self.ctx = ctx
        self.name = name
        self.doc = ctx.docs[name]


# --------------------------------------------------------------------------- 检查项发射器
def emit_attr_checks(
    cf: CmdFile,
    attrs: dict[str, Any],
    *,
    prefix: str = "attr",
    hard_all: bool = False,
) -> None:
    """把一辆车的 22 属性拆成跨实现可比量。

    `hard_all=True`（**落位确定的注入车**）：22 个字段全部逐值比较（含 x/y，容差 1e-3）。
    `hard_all=False`（**自然车**）：结构量（[`STATIC_ATTRS`]）逐值比较；动态量只发
    `soft=True` 的记录项 + 不变式（加速度公式）。
    """
    missing = [k for k in ATTRS22 if k not in attrs]
    cf.check(f"{prefix}.key_set", "set", sorted(k for k in attrs if k in ATTRS22),
             note="缺失键：" + ",".join(missing) if missing else "")
    for key in ATTRS22:
        if key not in attrs:
            continue
        val = attrs[key]
        if key in INT_ATTRS:
            cf.check(f"{prefix}.{key}", "int", _int(attrs, key))
        elif key in SOFT_INT_ATTRS:
            cf.check(f"{prefix}.{key}", "int", _int(attrs, key), soft=not hard_all)
        elif key == "vehicleType":
            cf.check(f"{prefix}.{key}", "text", str(val))
        elif key == "targetLaneIdList":
            cf.check(f"{prefix}.{key}", "json", val)
        elif key in STATIC_ATTRS or hard_all:
            cf.check(f"{prefix}.{key}", "num", _num(attrs, key), tol=1e-3)
        else:
            # 动态量：跨实现不可逐值比（轨迹不同），只记录 + 检查本侧不变式
            cf.check(f"{prefix}.{key}.value", "num", _num(attrs, key), tol=1e-3, soft=True)
    speed, last, accel = _num(attrs, "speed"), _num(attrs, "lastSpeed"), _num(attrs, "acceleration")
    if speed is not None and last is not None and accel is not None:
        cf.check(
            f"{prefix}.acceleration_formula",
            "bool",
            abs(accel - (speed - last) / PROBE_STEP) <= 5e-3,
            note="acceleration == (speed - lastSpeed) / dt",
        )
    if not hard_all:
        dist = _num(attrs, "distance")
        if dist is not None:
            cf.check(f"{prefix}.distance_nonneg", "bool", dist >= 0.0)


# --------------------------------------------------------------------------- 脚本：phase 定义
def _phase_reads_geometry(ctx: Ctx) -> None:
    """A1 前推点 + 三个车道距离（同 tick 立刻回读；不跨 step）。"""
    ctx.reset_scene()
    # 角色必须钉住**车道 2**：车道距离的左右符号取决于车与所查车道的相对位置，
    # 不钉车道会让两次会话取到不同侧、把「镜像」误判成不稳定（实测过）。
    vid, snap = ctx.await_pick(edge=1, lane=2, min_pos=50.0)
    if vid is None:
        vid, snap = ctx.await_pick(lane=2, min_pos=50.0)
    fp = ctx.cmd_file("getSingleVehicleForwardPathPoints")
    if vid is None:
        for cid in (
            "vehicle_role", "resp_raw", "points", "dist_zero", "dist_neg", "unknown_vehicle",
        ):
            fp.skip(cid, "找不到 pos>50 的自然车（角色缺货）")
        return
    a = snap[vid]
    fp.check("vehicle_role", "bool", not _is_transfer(a) and (_num(a, "position") or 0.0) > 0.0,
             note=f"role=natural edge={_int(a, 'edgeId')} pos={_num(a, 'position')}")
    raw = fp.call("getSingleVehicleForwardPathPoints", {"distance": 50.0, "vehicleId": vid}, vehicle=vid)
    fp.check("resp_raw", "text", raw.strip())
    fp.check("points", "json", _parse_points_text(raw), note="A1：pos>0 时本路网每路仅 1 几何段 ⇒ 期望 []")
    fp.check(
        "dist_zero",
        "text",
        fp.call("getSingleVehicleForwardPathPoints", {"distance": 0.0, "vehicleId": vid}, vehicle=vid),
    )
    fp.check(
        "dist_neg",
        "text",
        fp.call("getSingleVehicleForwardPathPoints", {"distance": -1.0, "vehicleId": vid}, vehicle=vid),
    )
    fp.check(
        "unknown_vehicle",
        "text",
        fp.call("getSingleVehicleForwardPathPoints", {"distance": 50.0, "vehicleId": "NO_SUCH_CAR"}),
    )

    for cmd, short in (
        ("getSingleVehicleDistanceToLaneLeft", "left"),
        ("getSingleVehicleDistanceToLaneRight", "right"),
        ("getSingleVehicleDistanceToLaneCenter", "center"),
    ):
        cf = ctx.cmd_file(cmd)
        lane = _int(a, "laneId")
        edge = _int(a, "edgeId")
        if lane is None or edge is None:
            cf.skip("own_lane", "角色缺 laneId/edgeId")
            continue
        raw = cf.call(cmd, {"laneId": lane, "vehicleId": vid}, vehicle=vid)
        val = _to_float(raw)
        cf.check("own_lane", "num", val, tol=1e-3, note=f"edge={edge} lane={lane}")
        cf.check("own_lane_expected", "bool", val is not None and abs(val - (0.0 if short == "center" else 1.75)) <= 1e-2,
                 note="车道宽 3.5 m ⇒ 中心线距离 0.0 / 左右边界 1.75")
        # 相邻车道（必须真实存在：lane 2 → 1；lane 1/3 → 2）
        neighbor = 1 if lane > 1 else 2
        raw_n = cf.call(cmd, {"laneId": neighbor, "vehicleId": vid}, vehicle=vid)
        cf.check("neighbor_lane", "num", _to_float(raw_n), tol=1e-3, note=f"lane={neighbor}")
        cf.check(
            "bad_lane",
            "text",
            cf.call(cmd, {"laneId": 99, "vehicleId": vid}, vehicle=vid),
        )


def _phase_reads_attrs(ctx: Ctx) -> None:
    """22 属性全集（自然车）+ 统计表（键集合 / `edgeAverageSpeed` 均值）。"""
    ctx.reset_scene()
    mi = ctx.cmd_file("getMultipleVehiclesInfo")
    v1, snap = ctx.await_pick(edge=1, min_pos=50.0)
    if v1 is None:
        v1, snap = ctx.await_pick(min_pos=50.0)
    v2 = None
    if v1 is not None:
        v2, snap = ctx.await_pick(min_pos=10.0, exclude=(v1,))
    if v1 is None or v2 is None:
        mi.skip("attrs", "自然车角色缺货（需要 2 辆）")
    else:
        val = mi.jcall("getMultipleVehiclesInfo", {"attributes": ATTRS22, "vehicleIdList": [v1, v2]})
        got = val.get(v1, {}) if isinstance(val, dict) else {}
        mi.check("both_ids_present", "bool", isinstance(val, dict) and v1 in val and v2 in val)
        emit_attr_checks(mi, got, prefix="attrs")
        mi.check(
            "unknown_vehicle",
            "text",
            mi.call("getMultipleVehiclesInfo", {"attributes": ATTRS22, "vehicleIdList": [v1, "NO_SUCH_CAR"]}),
        )
        mi.check(
            "unknown_attribute",
            "text",
            mi.call("getMultipleVehiclesInfo", {"attributes": ["foo"], "vehicleIdList": [v1]}),
        )

    st = ctx.cmd_file("getAllVehiclesStatistics")
    val = st.jcall("getAllVehiclesStatistics", {"attributes": STAT_ATTRS})
    if not isinstance(val, dict) or "__raw__" in val:
        st.skip("attr_keys", "统计表响应非 JSON dict")
        return
    used: set[str] = set()
    speeds: list[float] = []
    for per_vehicle in val.values():
        if not isinstance(per_vehicle, dict):
            continue
        used.update(per_vehicle)
        for per_edge in (per_vehicle.get("edgeAverageSpeed") or {}).values():
            if isinstance(per_edge, (int, float)):
                speeds.append(float(per_edge))
    st.check("attr_keys", "set", sorted(used), note="统计属性只应有 4 个")
    st.check("vehicle_count", "int", len(val), note="「曾出现过」的车数（轨迹相关，仅供参考）", soft=True)
    st.check(
        "edgeAverageSpeed_mean",
        "num_rel",
        round(sum(speeds) / len(speeds), 4) if speeds else None,
        tol=0.05,
        soft=True,
        note="全表均值：5% 相对容差仅作记录阈值 —— 实测原版**自身**两次会话就差 7.6%"
             "（28.6621 vs 26.6411），故差异不计失败",
    )
    st.check("unknown_attribute", "text",
             st.call("getAllVehiclesStatistics", {"attributes": ["foo"]}))


def _phase_inject_add(ctx: Ctx) -> None:
    """`addVehicle` / `addVehicleXY`（A6）：落位、未 step 的 22 属性、同 id 覆盖、一步位移。

    **顺序刻意排布**：所有「不 step」的观测放在前面（原版换道 NPE 一旦触发会清空整个场景，
    spike §0.2），需要 step 的「一步位移 / 出发增量清空」放最后并用 `try_step` 降级成 skip。
    """
    ctx.reset_scene()
    av = ctx.cmd_file("addVehicle")
    xy = ctx.cmd_file("addVehicleXY")
    dep = ctx.cmd_file("getDepartedVehicleIdList")

    raw_dep0 = dep.call("getDepartedVehicleIdList")
    dep.check("at_start_shape", "bool",
              raw_dep0.strip().startswith("[") and raw_dep0.strip().endswith("]"),
              note="warm-up 末步可能已有自然投放 ⇒ 只比形态，不比内容")
    dep.check("at_start_count", "int", len(_parse_list_text(raw_dep0)), soft=True)

    # --- addVehicle：未 step 的 22 属性（落位固定 ⇒ 全部字段跨实现可比）---
    resp = av.call("addVehicle", {
        "vehicleId": "P_ADD", "vehicleTypeId": 3, "edgeId": 1, "laneId": 1, "position": 100.0,
    }, vehicle="P_ADD")
    av.check("text", "text", resp)
    after = av.jcall("getAllVehiclesInfo", {"attributes": ATTRS22})
    got = after.get("P_ADD", {}) if isinstance(after, dict) else {}
    if got:
        emit_attr_checks(av, got, prefix="unstep", hard_all=True)
        av.check("unstep.speed_is_norm", "bool", abs((_num(got, "speed") or -1) - 16.67) <= 1e-2,
                 note="初速 = 车型 normSpeed 16.67")
    else:
        av.skip("unstep", "addVehicle 后回读不到 P_ADD")
    av.check("dup_id_text", "text", av.call("addVehicle", {
        "vehicleId": "P_ADD", "vehicleTypeId": 3, "edgeId": 1, "laneId": 1, "position": 100.0,
    }, vehicle="P_ADD"),
        note="实测：addVehicle 对已存在 id **报错**（不覆盖）；静默覆盖只发生在 addVehicleXY")
    av.check("bad_type_text", "text", av.call("addVehicle", {
        "vehicleId": "P_BADTYPE", "vehicleTypeId": 99, "edgeId": 1, "laneId": 1, "position": 100.0,
    }))
    av.check("bad_edge_text", "text", av.call("addVehicle", {
        "vehicleId": "P_BADEDGE", "vehicleTypeId": 3, "edgeId": 9, "laneId": 1, "position": 100.0,
    }))
    av.check("bad_lane_text", "text", av.call("addVehicle", {
        "vehicleId": "P_BADLANE", "vehicleTypeId": 3, "edgeId": 1, "laneId": 9, "position": 100.0,
    }))

    # --- 本步出发增量（外部 add 后不 step 直接查）---
    av.call("addVehicle", {
        "vehicleId": "P_DEP", "vehicleTypeId": 3, "edgeId": 1, "laneId": 2, "position": 120.0,
    }, vehicle="P_DEP")
    raw_dep = dep.call("getDepartedVehicleIdList")
    dep.check("contains_added", "bool", "P_DEP" in _parse_list_text(raw_dep))
    dep.check("shape", "bool", raw_dep.strip().startswith("[") and raw_dep.strip().endswith("]"))

    # --- A6：用真实车 x/y 回投 → 应落回同一 (edge, lane, position)（不 step）---
    snap = ctx.snap()
    src = ctx.pick(snap, min_pos=30.0, exclude=("P_ADD", "P_DEP", "P_STEP"))
    if src is None:
        xy.skip("roundtrip", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        sa = snap[src]
        sx, sy = _num(sa, "xCoordinate"), _num(sa, "yCoordinate")
        resp = xy.call("addVehicleXY", {
            "vehicleId": "P_XY", "vehicleTypeId": 3, "x": sx, "y": sy, "z": 0.0, "angle": 0.0,
        }, vehicle="P_XY")
        xy.check("text", "text", resp)
        got_xy = ctx.snap().get("P_XY", {})
        xy.check("edge_delta", "int",
                 None if _int(got_xy, "edgeId") is None
                 else _int(got_xy, "edgeId") - (_int(sa, "edgeId") or 0))
        xy.check("lane_delta", "int",
                 None if _int(got_xy, "laneId") is None
                 else _int(got_xy, "laneId") - (_int(sa, "laneId") or 0))
        xy.check("pos_delta", "num",
                 None if _num(got_xy, "position") is None or _num(sa, "position") is None
                 else round(_num(got_xy, "position") - _num(sa, "position"), 4), tol=1e-3,
                 note="A6：x/y 回投应落回原 position（吸附容差 1.75 m 只在横向）")
        xy.check("dup_id_text", "text", xy.call("addVehicleXY", {
            "vehicleId": "P_XY", "vehicleTypeId": 3, "x": sx, "y": sy, "z": 0.0, "angle": 0.0,
        }, vehicle="P_XY"), expected_diff=True,
            note="已记已知差异：原版同 id 静默覆盖（返回成功），本实现按 id 冲突报错")
        xy.check("off_road_text", "text", xy.call("addVehicleXY", {
            "vehicleId": "P_OFF", "vehicleTypeId": 3, "x": 0.0, "y": 0.0, "z": 0.0, "angle": 0.0,
        }))

    # --- 一步位移（放最后：最容易撞上原版换道 NPE）---
    resp = av.call("addVehicle", {
        "vehicleId": "P_STEP", "vehicleTypeId": 3, "edgeId": 1, "laneId": 1, "position": 100.0,
    }, vehicle="P_STEP")
    av.note(f"addVehicle(edge1,lane1,100) -> {resp!r}")
    pos0 = _num(ctx.snap().get("P_STEP", {}), "position")
    if "成功" not in resp:
        av.skip("one_step_pos_delta", f"addVehicle 未成功：{resp!r}")
        dep.skip("cleared_after_step", "addVehicle 未成功")
        return
    if not ctx.try_step(1):
        av.skip("one_step_pos_delta", "原版换道 NPE 整场景重置（spike §0.2），本段无法观测")
        dep.skip("cleared_after_step", "原版换道 NPE 整场景重置（spike §0.2）")
        return
    pos1 = _num(ctx.snap().get("P_STEP", {}), "position")
    av.check("one_step_pos_delta", "num",
             None if pos0 is None or pos1 is None else round(pos1 - pos0, 4), tol=0.02,
             note="外部加车一步位移（原版第 1 步 speed 不变 ⇒ +1.667 m；本实现第 1 步即加速 ⇒ +1.737 m）")
    raw_dep1 = dep.call("getDepartedVehicleIdList")
    dep.check("cleared_after_step", "bool", "P_STEP" not in _parse_list_text(raw_dep1))


def _phase_arrive(ctx: Ctx) -> None:
    """`getArrivedVehicleIdList`：终点边末端加车 → 驶出 → 进 arrived 增量表。"""
    ctx.reset_scene()
    ar = ctx.cmd_file("getArrivedVehicleIdList")
    ar.call("getArrivedVehicleIdList")
    resp = ar.call("addVehicle", {
        "vehicleId": "P_ARR", "vehicleTypeId": 3, "edgeId": 4, "laneId": 1, "position": 290.0,
    }, vehicle="P_ARR")
    ar.note(f"addVehicle(edge4,lane1,290) -> {resp!r}")
    steps = 0
    arrived = False
    pos_first: float | None = None
    speed_first: float | None = None
    speed_trace: list[float] = []
    for _ in range(20):
        if not ctx.try_step(1):
            break
        steps += 1
        if steps == 1:
            snap1 = ctx.snap().get("P_ARR", {})
            pos_first = _num(snap1, "position")
            speed_first = _num(snap1, "speed")
        if steps <= 6:
            sp = _num(ctx.snap().get("P_ARR", {}), "speed")
            if sp is not None:
                speed_trace.append(round(sp, 4))
        if "P_ARR" in _parse_list_text(ctx.call("getArrivedVehicleIdList")):
            arrived = True
            break
    raw = ar.call("getArrivedVehicleIdList") if arrived else ""
    ar.check("first_step_pos_delta", "num",
             None if pos_first is None else round(pos_first - 290.0, 4), tol=0.02,
             expected_diff=True,
             note="已记已知差异（TD-16）：外部加车（初速 = normSpeed 16.67）+ 1 步，"
                  "原版第 1 步 speed 仍为 16.67 ⇒ 位移 1.667 m；本实现第 1 步即 17.37 ⇒ 1.737 m")
    ar.check("first_step_speed", "num", speed_first, tol=1e-3,
             expected_diff=True,
             note="已记已知差异（TD-16）：第 1 步后的 speed，原版保持 16.67（加速延后 4 步），"
                  "本实现第 1 步即 17.37；机理未明（lastSpeed=0 / isMoved 是否抑制前 N 步），本批已裁决不修")
    ar.check("speed_trace", "json", speed_trace, soft=True,
             note="外部加车后第 1..6 步的 speed 序列（步内顺序的完整证据，动态量仅记录）")
    if arrived:
        ar.check("text", "text", raw)
        ar.check("contains_added", "bool", True)
        ar.check("shape", "bool", raw.strip().startswith("[") and raw.strip().endswith("]"))
        ar.check("steps_to_arrive", "int", steps)
        ar.check("removed_from_ids", "bool",
                 "P_ARR" not in _parse_list_text(ctx.call("getVehicleIdList")))
    else:
        for cid in ("text", "contains_added", "shape", "steps_to_arrive", "removed_from_ids"):
            ar.skip(cid, f"{steps} 步内未观测到 P_ARR 进 arrived（或场景被重置）")


def _phase_route(ctx: Ctx) -> None:
    """A7：`routeEdgeId`/`nextEdgeId` 自然值 + `"1 2"` 改写 + 延后生效 + 错误面。"""
    ctx.reset_scene()
    r1 = ctx.cmd_file("setSingleVehicleRoute")
    v, snap = ctx.await_pick(edge=1, min_pos=30.0)
    if v is None:
        v, snap = ctx.await_pick(min_pos=30.0)
    if v is None:
        r1.skip("base_route_edge", "路段 1 上无 pos>50 的自然车")
    else:
        r1.check("base_route_edge", "int", _int(snap[v], "routeEdgeId"), note="A7：自然车应为行程终点边 4")
        r1.check("base_next_edge", "int", _int(snap[v], "nextEdgeId"), note="A7：自然车应为唯一后继 2")
        r1.check("text", "text",
                 r1.call("setSingleVehicleRoute", {"route": "1 2", "vehicleId": v}, vehicle=v))
        got = ctx.snap().get(v, {})
        r1.check("route_edge_after", "int", _int(got, "routeEdgeId"), note="A7：设 \"1 2\" 后应变 2")
        r1.check("next_edge_unchanged", "int", _int(got, "nextEdgeId"))
        r1.check("text_future", "text",
                 r1.call("setSingleVehicleRoute", {"route": "2 3", "vehicleId": v}, vehicle=v))
        got2 = ctx.snap().get(v, {})
        r1.check("future_edge_no_immediate", "bool",
                 _int(got2, "routeEdgeId") == _int(got, "routeEdgeId"),
                 note="routeMap 只登记未来转向；未到达时不改 routeEdgeId")
        r1.check("unknown_vehicle", "text",
                 r1.call("setSingleVehicleRoute", {"route": "1 2", "vehicleId": "NO_SUCH"}))
        r1.check("bad_token", "text",
                 r1.call("setSingleVehicleRoute", {"route": "2.0 3", "vehicleId": v}, vehicle=v))
        r1.check("single_token_success", "text",
                 r1.call("setSingleVehicleRoute", {"route": "abc", "vehicleId": v}, vehicle=v))

    r2 = ctx.cmd_file("setMultipleVehiclesRoute")
    pair, _ = ctx.await_pick_many(2, edge=1, min_pos=5.0, exclude=(v,) if v else ())
    if len(pair) < 2:
        pair, _ = ctx.await_pick_many(2, edge=1, min_pos=0.0, natural=False)
    if len(pair) < 2:
        pair, _ = ctx.await_pick_many(2, min_pos=5.0)
    if len(pair) < 2:
        r2.skip("text", f"不足 2 辆自然车；{ctx.describe(ctx.snap())}")
    else:
        # `routeEdgeId` 的**自然值**已在 setSingleVehicleRoute.json 断言（=4），这里只断言改后
        # 取值（无论基线是 4 还是 2，`"1 2"` 之后都应是 2），避免同 phase 内先前写入污染基线。
        before_pair = {vid: _int(ctx.snap().get(vid, {}), "routeEdgeId") for vid in pair}
        r2.check("text", "text",
                 r2.call("setMultipleVehiclesRoute", {"routeList": ["1 2", "1 2"], "vehicleIdList": pair}))
        got = ctx.snap()
        r2.check("route_edge_after", "int", _int(got.get(pair[0], {}), "routeEdgeId"),
                 note=f"改前={before_pair[pair[0]]}；\"1 2\" 后应为 2")
        r2.check("route_edge_after_2", "int", _int(got.get(pair[1], {}), "routeEdgeId"),
                 note=f"改前={before_pair[pair[1]]}；\"1 2\" 后应为 2")
        r2.check("length_mismatch", "text", r2.call("setMultipleVehiclesRoute", {
            "routeList": ["1 2"], "vehicleIdList": pair,
        }))
        r2.check("non_string_element", "text", r2.call("setMultipleVehiclesRoute", {
            "routeList": [1, 2], "vehicleIdList": pair,
        }))
        r2.check("empty_lists", "text", r2.call("setMultipleVehiclesRoute", {
            "routeList": [], "vehicleIdList": [],
        }))


def _phase_speed(ctx: Ctx) -> None:
    """A9：`setSingleVehicleSpeed` 一步语义 + `setMultipleVehiclesSpeed` 逐车取值/不回滚。"""
    ctx.reset_scene()
    s1 = ctx.cmd_file("setSingleVehicleSpeed")
    v, snap = ctx.await_pick(edge=1, min_pos=50.0)
    if v is None:
        v, snap = ctx.await_pick(min_pos=50.0)
    if v is None:
        s1.skip("step1_speed", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        before = _num(snap[v], "speed")
        s1.check("text", "text", s1.call("setSingleVehicleSpeed", {"speed": 5.0, "vehicleId": v}, vehicle=v))
        now = _num(ctx.snap().get(v, {}), "speed")
        s1.check("no_immediate_change", "bool",
                 before is not None and now is not None and abs(now - before) <= 1e-6,
                 note="命令只写 nextSpeed，不即时改 speed")
        if ctx.try_step(1):
            after1 = _num(ctx.snap().get(v, {}), "speed")
            s1.check("step1_speed", "num", after1, tol=1e-3, note="A9：第 1 步 speed 应恰为 5.0")
            if ctx.try_step(1):
                after2 = _num(ctx.snap().get(v, {}), "speed")
                s1.check("step2_resumed", "bool", after2 is not None and after2 > 5.0 + 1e-6,
                         note="A9：第 2 步受控标记复位、恢复跟驰")
                s1.check("step2_speed", "num", after2, tol=1e-3,
                         note="A9：原版实测 5.7（5.0 + maxAccel·dt）")
            else:
                s1.skip("step2_resumed", "第 2 步触发场景重置")
                s1.skip("step2_speed", "第 2 步触发场景重置")
        else:
            s1.skip("step1_speed", "第 1 步触发场景重置")
            s1.skip("step2_resumed", "第 1 步触发场景重置")
            s1.skip("step2_speed", "第 1 步触发场景重置")
        s1.check("unknown_vehicle", "text",
                 s1.call("setSingleVehicleSpeed", {"speed": 5.0, "vehicleId": "NO_SUCH"}))

    s2 = ctx.cmd_file("setMultipleVehiclesSpeed")
    pair, _ = ctx.await_pick_many(2, min_pos=20.0)
    if len(pair) < 2:
        s2.skip("step1_speeds", "不足 2 辆自然车")
        return
    s2.check("text", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": [7.0, 8.0], "vehicleIdList": pair,
    }))
    if not ctx.try_step(1):
        for cid in ("step1_speed_0", "step1_speed_1", "step2_resumed_0", "step2_resumed_1"):
            s2.skip(cid, "步进触发场景重置")
        return
    got = ctx.snap()
    s2.check("step1_speed_0", "num", _num(got.get(pair[0], {}), "speed"), tol=1e-3)
    s2.check("step1_speed_1", "num", _num(got.get(pair[1], {}), "speed"), tol=1e-3)
    if not ctx.try_step(1):
        s2.skip("step2_resumed_0", "步进触发场景重置")
        s2.skip("step2_resumed_1", "步进触发场景重置")
        return
    got2 = ctx.snap()
    # 受控只维持一步 ⇒ 第 2 步速度不再等于注入值（可能升也可能降：它已回到跟驰）
    for idx, injected in ((0, 7.0), (1, 8.0)):
        sp = _num(got2.get(pair[idx], {}), "speed")
        s2.check(f"step2_resumed_{idx}", "bool", sp is not None and abs(sp - injected) > 1e-6,
                 note=f"注入值 {injected}，第 2 步应回到跟驰（不等于注入值，方向由前车决定）")
    s2.check("length_mismatch", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": [7.0], "vehicleIdList": pair,
    }))
    s2.check("empty_lists", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": [], "vehicleIdList": [],
    }))
    s2.check("unknown_vehicle", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": [7.0, 8.0], "vehicleIdList": [pair[0], "NO_SUCH"],
    }))
    s2.check("non_number_element", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": ["x", 8.0], "vehicleIdList": pair,
    }))
    s2.check("non_string_id", "text", s2.call("setMultipleVehiclesSpeed", {
        "speedList": [7.0, 8.0], "vehicleIdList": [1, 2],
    }))


def _phase_accel(ctx: Ctx) -> None:
    """`setSingleVehicleAcceleration` / `setMultipleVehiclesAcceleration`：`speed + a·dt` 一步语义。"""
    ctx.reset_scene()
    a1 = ctx.cmd_file("setSingleVehicleAcceleration")
    v, snap = ctx.await_pick(edge=1, min_pos=50.0)
    if v is None:
        v, snap = ctx.await_pick(min_pos=50.0)
    if v is None:
        a1.skip("one_step_delta", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        before = _num(snap[v], "speed")
        a1.check("text", "text", a1.call("setSingleVehicleAcceleration",
                                        {"acceleration": 1.0, "vehicleId": v}, vehicle=v))
        if ctx.try_step(1):
            after = _num(ctx.snap().get(v, {}), "speed")
            a1.check("one_step_delta", "num",
                     None if before is None or after is None else round(after - before, 4), tol=1e-2,
                     note="a·dt = 1.0 × 0.1 = +0.1")
        else:
            a1.skip("one_step_delta", "步进触发场景重置")
        a1.check("unknown_vehicle", "text",
                 a1.call("setSingleVehicleAcceleration", {"acceleration": 1.0, "vehicleId": "NO_SUCH"}))

    a2 = ctx.cmd_file("setMultipleVehiclesAcceleration")
    pair, _ = ctx.await_pick_many(2, min_pos=20.0)
    if len(pair) < 2:
        a2.skip("one_step_delta_0", "不足 2 辆自然车")
        return
    before = ctx.snap()
    a2.check("text", "text", a2.call("setMultipleVehiclesAcceleration", {
        "accelerationList": [2.0, -1.0], "vehicleIdList": pair,
    }))
    if not ctx.try_step(1):
        a2.skip("one_step_delta_0", "步进触发场景重置")
        a2.skip("one_step_delta_1", "步进触发场景重置")
        return
    after = ctx.snap()
    for idx, expected in ((0, 0.2), (1, -0.1)):
        b = _num(before.get(pair[idx], {}), "speed")
        af = _num(after.get(pair[idx], {}), "speed")
        a2.check(f"one_step_delta_{idx}", "num",
                 None if b is None or af is None else round(af - b, 4), tol=1e-2,
                 note=f"a·dt = {expected:+.1f}")
    a2.check("length_mismatch", "text", a2.call("setMultipleVehiclesAcceleration", {
        "accelerationList": [1.0], "vehicleIdList": pair,
    }))
    a2.check("empty_lists", "text", a2.call("setMultipleVehiclesAcceleration", {
        "accelerationList": [], "vehicleIdList": [],
    }))
    a2.check("unknown_vehicle", "text", a2.call("setMultipleVehiclesAcceleration", {
        "accelerationList": [1.0, 1.0], "vehicleIdList": [pair[0], "NO_SUCH"],
    }))


def _phase_maxspeed(ctx: Ctx) -> None:
    """A8：单车 maxSpeed 写入的**共享覆盖面** + VSL 生效方向（`limit/3.6`）。"""
    ctx.reset_scene()
    m1 = ctx.cmd_file("setSingleVehicleMaxSpeed")
    v, snap = ctx.await_pick(id_prefix="1_", min_pos=10.0)
    if v is None:
        v, snap = ctx.await_pick(min_pos=10.0)
    if v is None:
        m1.skip("target_value", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        m1.check("text", "text", m1.call("setSingleVehicleMaxSpeed",
                                        {"maxSpeed": 10.0, "vehicleId": v}, vehicle=v))
        got = ctx.snap()
        m1.check("target_value", "num", _num(got.get(v, {}), "maxSpeed"), tol=1e-3)
        changed = [k for k, a in got.items() if abs((_num(a, "maxSpeed") or 0) - 10.0) <= 1e-3]
        m1.check("coverage_count", "int", len(changed), expected_diff=True,
                 note="已记已知差异：原版按「车型实例」共享（本路网 1_* 与 5_* 两组），"
                      "本实现按 type_id 单键 ⇒ 覆盖面不同（spike §Q6）")

    m2 = ctx.cmd_file("setMultipleVehiclesMaxSpeed")
    pair, _ = ctx.await_pick_many(2, min_pos=10.0)
    if len(pair) < 2:
        m2.skip("target_value_0", "不足 2 辆自然车")
    else:
        m2.check("text", "text", m2.call("setMultipleVehiclesMaxSpeed", {
            "maxSpeedList": [20.0, 20.0], "vehicleIdList": pair,
        }))
        got = ctx.snap()
        m2.check("target_value_0", "num", _num(got.get(pair[0], {}), "maxSpeed"), tol=1e-3)
        m2.check("target_value_1", "num", _num(got.get(pair[1], {}), "maxSpeed"), tol=1e-3)
        m2.check("length_mismatch", "text", m2.call("setMultipleVehiclesMaxSpeed", {
            "maxSpeedList": [20.0], "vehicleIdList": pair,
        }))
        m2.check("empty_lists", "text", m2.call("setMultipleVehiclesMaxSpeed", {
            "maxSpeedList": [], "vehicleIdList": [],
        }))

    # VSL：限速 60 km/h ⇒ 16.6667 m/s；观察最多 60 步内的 maxSpeed 取值集合
    m1.check("rsu_text", "text", m1.call("setRsuSpeedLimit",
                                        {"rsuId": RSU_ID, "speedLimitKmh": 60.0}))
    seen: list[float] = []
    limit_step: int | None = None
    target_val: float | None = None
    for k in range(1, 61):
        if not ctx.try_step(1):
            break
        snap_ms = ctx.snap(["maxSpeed"])
        vals = {round(_num(a, "maxSpeed") or -1.0, 4) for a in snap_ms.values()}
        for val in sorted(vals):
            if val >= 0 and val not in seen:
                seen.append(val)
        if limit_step is None and any(abs(val - 60.0 / 3.6) <= 1e-3 for val in vals):
            limit_step = k
            target_val = _num(snap_ms.get(v, {}), "maxSpeed") if v else None
            if target_val is None:
                for cand in sorted(snap_ms):
                    if cand.startswith("1_"):
                        target_val = _num(snap_ms[cand], "maxSpeed")
                        break
            break
    m1.check("vsl_limit_observed", "bool", limit_step is not None,
             note=f"观察窗口（≤60 步）内首次出现 60/3.6 的步数={limit_step}")
    m1.check("vsl_target_value", "num", target_val, tol=1e-3, soft=True,
             note="A8：组内目标车的 maxSpeed 期望 16.6667。**实测该观测不稳定**（原版自身两次会话"
                  "可差到 16.6667 vs 20.0：取决于哪个车型实例先进入 VSL 区），故只记录不判失败")
    m1.check("vsl_discards_prior", "bool",
             target_val is not None and abs(target_val - 20.0) > 1e-3,
             soft=True,
             note="A8：VSL 生效后此前的单车写入（20.0）被覆盖；同上，实例分组导致该观测不稳定")
    m1.check("vsl_seen_values", "set", sorted(seen), soft=True, note="窗口内出现过的 maxSpeed 取值")


def _phase_lane(ctx: Ctx) -> None:
    """目标车道两条命令：单车不瞬移；多车为**已记已知差异**（原版恒抛 CCE）。"""
    ctx.reset_scene()
    l1 = ctx.cmd_file("setSingleVehicleTargetLane")
    v, snap = ctx.await_pick(min_pos=50.0)
    if v is None:
        l1.skip("no_teleport", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        lane = _int(snap[v], "laneId") or 1
        target = 1 if lane == 2 else 2
        l1.check("text", "text", l1.call("setSingleVehicleTargetLane",
                                        {"laneId": target, "vehicleId": v}, vehicle=v))
        got = ctx.snap().get(v, {})
        l1.check("no_teleport", "bool", _int(got, "laneId") == lane,
                 note="命令只写 finalTargetLaneId，下一步换道决策才生效")
        l1.check("bad_lane", "text", l1.call("setSingleVehicleTargetLane",
                                            {"laneId": 99, "vehicleId": v}, vehicle=v))
        l1.check("unknown_vehicle", "text", l1.call("setSingleVehicleTargetLane",
                                                   {"laneId": 1, "vehicleId": "NO_SUCH"}))

    l2 = ctx.cmd_file("setMultipleVehiclesTargetLane")
    pair, _ = ctx.await_pick_many(2, min_pos=10.0)
    if len(pair) < 2:
        l2.skip("text", "不足 2 辆自然车")
        return
    l2.check("text", "text", l2.call("setMultipleVehiclesTargetLane", {
        "laneIdList": [2, 2], "vehicleIdList": pair,
    }), expected_diff=True,
        note="已记已知差异：原版 `(Integer)` 强转 Gson Double ⇒ 任何 ≥1 数字元素都抛 CCE，"
             "本实现按意图实现并返回成功（spike §Q4(f)，CONSENSUS §4.3）")
    l2.check("empty_lists", "text", l2.call("setMultipleVehiclesTargetLane", {
        "laneIdList": [], "vehicleIdList": [],
    }))


def _phase_move(ctx: Ctx) -> None:
    """`moveSingleVehicle` 冻结语义 / `moveMultipleVehicles` / `removeVehicle`。"""
    ctx.reset_scene()
    mv = ctx.cmd_file("moveSingleVehicle")
    v, snap = ctx.await_pick(min_pos=50.0)
    if v is None:
        mv.skip("frozen", f"自然车角色缺货；{ctx.describe(snap)}")
    else:
        a = snap[v]
        x, y = _num(a, "xCoordinate"), _num(a, "yCoordinate")
        p0, s0 = _num(a, "position"), _num(a, "speed")
        mv.check("text", "text", mv.call("moveSingleVehicle",
                                        {"vehicleId": v, "x": x, "y": y, "z": 0.0, "angle": 0.0},
                                        vehicle=v))
        got = ctx.snap().get(v, {})
        p1, s1 = _num(got, "position"), _num(got, "speed")
        mv.check("pos_delta", "num",
                 None if p0 is None or p1 is None else round(p1 - p0, 4), tol=0.02,
                 note="A6：移到自己 x/y 应落回原 position")
        if not ctx.try_step(5):
            mv.skip("frozen_pos", "步进触发场景重置")
            mv.skip("frozen_speed", "步进触发场景重置")
            mv.skip("speed_kept_value", "步进触发场景重置")
        else:
            got5 = ctx.snap().get(v, {})
            p5, s5 = _num(got5, "position"), _num(got5, "speed")
            mv.check("frozen_pos", "bool",
                     p1 is not None and p5 is not None and abs(p5 - p1) <= 1e-6,
                     note="5 步后 position 不变（冻结）")
            mv.check("frozen_speed", "bool",
                     s1 is not None and s5 is not None and abs(s5 - s1) <= 1e-6,
                     note="冻结车 speed 保持原值（不归零）")
            mv.check("speed_kept_value", "num", s5, tol=1e-3, soft=True, note=f"移动前 speed={s0}")
        mv.check("unknown_vehicle", "text", mv.call("moveSingleVehicle",
                                                   {"vehicleId": "NO_SUCH", "x": 0.0, "y": 0.0,
                                                    "z": 0.0, "angle": 0.0}))
        mv.check("off_road", "text", mv.call("moveSingleVehicle",
                                            {"vehicleId": v, "x": 0.0, "y": 0.0, "z": 0.0,
                                             "angle": 0.0}, vehicle=v))

    mv2 = ctx.cmd_file("moveMultipleVehicles")
    pair, _ = ctx.await_pick_many(2, min_pos=10.0)
    if len(pair) < 2:
        mv2.skip("text", "不足 2 辆自然车")
    else:
        before = ctx.snap()
        xs = [_num(before[pair[0]], "xCoordinate"), _num(before[pair[1]], "xCoordinate")]
        ys = [_num(before[pair[0]], "yCoordinate"), _num(before[pair[1]], "yCoordinate")]
        mv2.check("text", "text", mv2.call("moveMultipleVehicles", {
            "vehicleIdList": pair, "xList": xs, "yList": ys,
            "zList": [0.0, 0.0], "angleList": [0.0, 0.0],
        }))
        p_before = {vid: _num(before[vid], "position") for vid in pair}
        if not ctx.try_step(5):
            for idx in range(len(pair)):
                mv2.skip(f"frozen_{idx}", "步进触发场景重置")
            return
        after = ctx.snap()
        for idx, vid in enumerate(pair):
            p_after = _num(after.get(vid, {}), "position")
            pb = p_before[vid]
            mv2.check(f"frozen_{idx}", "bool",
                      p_after is not None and pb is not None and abs(p_after - pb) <= 1e-6)
        mv2.check("length_mismatch", "text", mv2.call("moveMultipleVehicles", {
            "vehicleIdList": pair, "xList": [0.0], "yList": ys,
            "zList": [0.0, 0.0], "angleList": [0.0, 0.0],
        }))

    rmv = ctx.cmd_file("removeVehicle")
    vid, _ = ctx.await_pick(min_pos=0.0)
    if vid is None:
        rmv.skip("text", "无车可移除")
        return
    rmv.check("text", "text", rmv.call("removeVehicle", {"vehicleId": vid}, vehicle=vid))
    rmv.check("gone_from_ids", "bool", vid not in _parse_list_text(ctx.call("getVehicleIdList")))
    rmv.check("not_in_arrived", "bool", vid not in _parse_list_text(ctx.call("getArrivedVehicleIdList")))
    stats = ctx.jcall("getAllVehiclesStatistics", {"attributes": ["edgeEntranceTime"]})
    rmv.check("kept_in_statistics", "bool", isinstance(stats, dict) and vid in stats,
              note="原版 removeVehicle 不删 allVehicleMap ⇒ 统计残留")
    # 同一 id 再移除：报错文案里含车辆 id（轨迹相关），故只比「是否失败」+ 固定 id 的完整文案
    again = rmv.call("removeVehicle", {"vehicleId": vid}, vehicle=vid)
    rmv.check("second_remove_fails", "bool", "失败" in again, note=f"原文：{again}")
    rmv.check("unknown_vehicle", "text",
              rmv.call("removeVehicle", {"vehicleId": "NO_SUCH_CAR"}))


#: 脚本：`(phase 名, phase 函数, 该 phase 产出的命令文件名)`。
#: 每个 phase 自己 `start` 一次（= 重载路网 + reset），互不依赖；同一 phase 内的命令共享一个场景。
PHASES: list[tuple[str, Callable[[Ctx], None], tuple[str, ...]]] = [
    ("reads_geometry", _phase_reads_geometry, (
        "getSingleVehicleForwardPathPoints",
        "getSingleVehicleDistanceToLaneLeft",
        "getSingleVehicleDistanceToLaneRight",
        "getSingleVehicleDistanceToLaneCenter",
    )),
    ("reads_attrs", _phase_reads_attrs, ("getMultipleVehiclesInfo", "getAllVehiclesStatistics")),
    ("inject_add", _phase_inject_add, (
        "addVehicle", "addVehicleXY", "getDepartedVehicleIdList",
    )),
    ("arrive", _phase_arrive, ("getArrivedVehicleIdList",)),
    ("route", _phase_route, ("setSingleVehicleRoute", "setMultipleVehiclesRoute")),
    ("speed", _phase_speed, ("setSingleVehicleSpeed", "setMultipleVehiclesSpeed")),
    ("accel", _phase_accel, ("setSingleVehicleAcceleration", "setMultipleVehiclesAcceleration")),
    ("maxspeed", _phase_maxspeed, ("setSingleVehicleMaxSpeed", "setMultipleVehiclesMaxSpeed")),
    ("lane", _phase_lane, ("setSingleVehicleTargetLane", "setMultipleVehiclesTargetLane")),
    ("move", _phase_move, ("moveSingleVehicle", "moveMultipleVehicles", "removeVehicle")),
]
"""对拍脚本的 phase 划分（phase ↔ 命令文件一一对应，便于重跑时整段作废）。"""

COMMANDS: tuple[str, ...] = tuple(sorted({c for _, _, files in PHASES for c in files}))
"""23 条命令的完整清单（= 落盘文件数）。"""


def run_script(
    side: str,
    sim: SocketSim,
    start_params: dict[str, Any],
    warmup: int = DEFAULT_WARMUP,
    log: Callable[[str], None] = print,
    attempts: int = 3,
) -> dict[str, dict[str, Any]]:
    """在一条已连通的连接上执行**全部 phase**，返回 `{命令: 文档}`。

    每个 phase 自己 `start`；遇到 [`SceneReset`]（原版换道 NPE 整场景重置）或
    [`SceneUnavailable`]（`start` 失败/无车）时**整段作废重跑**（上限 `attempts` 轮），
    仍失败则该 phase 的命令文件**整份丢弃** ⇒ 由 diff 归入「原版未确认」（不半真半假地留着）。
    """
    ctx = Ctx(side, sim, start_params, log=log, warmup=warmup)
    for name, fn, files in PHASES:
        ok = False
        for attempt in range(1, attempts + 1):
            ctx.drop(files)
            try:
                fn(ctx)
                ctx.mark_sentinel(files)
                log(f"  [{side}] phase {name} ok（attempt {attempt}）")
                ok = True
                break
            except SceneReset as exc:
                log(f"  [{side}] phase {name} 作废（attempt {attempt}）：{exc}")
                time.sleep(1.0)
            except SceneUnavailable as exc:
                log(f"  [{side}] phase {name} 不可用（attempt {attempt}）：{exc}")
                time.sleep(2.0)
                if attempt >= attempts:
                    raise
        if not ok:
            ctx.drop(files)
            log(f"  [{side}] phase {name} 全部重试用尽：{','.join(files)} 记为未确认")
    for cmd in COMMANDS:
        ctx.docs.setdefault(cmd, {
            "schema": 1, "side": side, "command": cmd,
            "calls": [], "checks": {}, "notes": ["phase 未能完成（场景重置或角色缺货）"],
        })
    ctx.docs["_meta"] = {
        "schema": 1,
        "side": side,
        "commands": list(COMMANDS),
        "warmup_steps": warmup,
        "steps_total": ctx.steps_total,
        "sentinel_resets": ctx.sentinel_resets,
        "assumptions": {
            "A1": ["getSingleVehicleForwardPathPoints.points"],
            "A2": ["getMultipleVehiclesInfo.attrs.targetLaneIdList"],
            "A6": ["addVehicleXY.pos_delta", "addVehicleXY.dup_id_text", "moveSingleVehicle.pos_delta"],
            "A7": ["setSingleVehicleRoute.base_route_edge", "setSingleVehicleRoute.route_edge_after",
                   "setSingleVehicleRoute.base_next_edge"],
            "A8": ["setSingleVehicleMaxSpeed.target_value", "setSingleVehicleMaxSpeed.vsl_limit_observed",
                   "setSingleVehicleMaxSpeed.coverage_count"],
            "A9": ["setSingleVehicleSpeed.step1_speed", "setSingleVehicleSpeed.step2_resumed",
                   "setSingleVehicleSpeed.step2_speed"],
        },
    }
    return ctx.docs


# --------------------------------------------------------------------------- 原版起停
def launch_orig(
    java: str,
    jar: str,
    port: int,
    log_path: str,
    timeout: float = 90.0,
) -> tuple[subprocess.Popen[bytes], SocketSim]:
    """起原版 jar（必须 `-Dfile.encoding=UTF-8`，否则中文应答 GBK 乱码）并等端口就绪。"""
    for path, what in ((java, "java 可执行文件"), (jar, "原版 jar")):
        if not os.path.exists(path):
            raise SceneUnavailable(f"{what}不存在：{path}")
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    fh = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        [java, "-Dfile.encoding=UTF-8", "-jar", jar],
        stdout=fh,
        stderr=subprocess.STDOUT,
        **no_window(),
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            sim = SocketSim(port=port, timeout=30.0)
            return proc, sim
        except OSError:
            if proc.poll() is not None:
                raise SceneUnavailable(f"原版 jar 已退出（exit={proc.returncode}），日志见 {log_path}")
            time.sleep(0.5)
    proc.terminate()
    raise SceneUnavailable(f"原版端口 {port} 在 {timeout:.0f}s 内未就绪，日志见 {log_path}")


def stop_proc(proc: subprocess.Popen[bytes] | None) -> None:
    """收尾杀进程（terminate → wait → kill），失败不静默。"""
    if proc is None:
        return
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=10)


# --------------------------------------------------------------------------- 降级路径
PENDING_ASSUMPTIONS = {
    "A1": "getSingleVehicleForwardPathPoints 对 pos>0 的车是否恒返回 []（1 几何段推断）",
    "A2": "targetLaneIdList 在本路网是否恒为 []",
    "A6": "addVehicleXY 的 x/y 吸附容差与同 id 覆盖行为",
    "A7": "routeEdgeId 自然值是否 = 行程终点边 4、nextEdgeId 是否 = 2；设 \"1 2\" 后是否变 2",
    "A8": "setSingleVehicleMaxSpeed 的共享覆盖面与 VSL 生效值（limit/3.6）",
    "A9": "setSingleVehicleSpeed 的受控是否只维持一步（step1=5.0 / step2 恢复跟驰）",
}


def write_unavailable(out_dir: str, lines: Sequence[str]) -> None:
    """降级路径：把试过的命令与报错原文写 `UNAVAILABLE.log` + 未确认假设写 `ASSUMPTIONS_PENDING.md`。"""
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "UNAVAILABLE.log"), "w", encoding="utf-8") as fh:
        fh.write("环境不可用：原版在线对拍未能执行。\n\n")
        fh.write("\n".join(lines) + "\n")
    with open(os.path.join(out_dir, "ASSUMPTIONS_PENDING.md"), "w", encoding="utf-8") as fh:
        fh.write("# T-110 未确认假设（原版不可用，降级路径）\n\n")
        fh.write("下列假设**未**由原版在线实测确认，仍需后续票跟进：\n\n")
        for key, text in PENDING_ASSUMPTIONS.items():
            fh.write(f"- **{key}**：{text}\n")


# --------------------------------------------------------------------------- 落盘
def write_docs(out_dir: str, docs: dict[str, dict[str, Any]]) -> list[str]:
    """把每个命令文档写成 `<out_dir>/<命令>.json`，返回写入的文件名列表。"""
    os.makedirs(out_dir, exist_ok=True)
    written: list[str] = []
    for name, doc in sorted(docs.items()):
        path = os.path.join(out_dir, f"{name}.json")
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2, sort_keys=True)
            fh.write("\n")
        written.append(path)
    return written


def main(argv: list[str] | None = None) -> int:
    """CLI 入口：起原版 → 执行脚本 → 落黄金响应。"""
    ap = argparse.ArgumentParser(description="对原版 LiikeSim 发 M1 的 23 条车辆命令并落黄金响应")
    ap.add_argument("--net", default=DEFAULT_NET, help="路网 XML（会写进 start 请求，不入库到 json）")
    ap.add_argument("--jar", default=DEFAULT_JAR, help="原版 simapp-socket.jar")
    ap.add_argument("--java", default=DEFAULT_JAVA, help="java 可执行文件")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="原版端口（默认 7000，独占）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="黄金响应输出目录")
    ap.add_argument("--warmup", type=int, default=DEFAULT_WARMUP, help="每个 phase 的 warm-up 步数")
    ap.add_argument("--attach", action="store_true", help="连一个已在跑的原版（不负责起停）")
    ap.add_argument("--log", default="", help="日志文件路径（默认 <out>/probe.log）")
    args = ap.parse_args(argv)

    out_dir = args.out
    os.makedirs(out_dir, exist_ok=True)
    log_path = args.log or os.path.join(out_dir, "probe.log")
    log_fh = open(log_path, "w", encoding="utf-8")

    def log(msg: str = "") -> None:
        print(msg, flush=True)
        log_fh.write(msg + "\n")
        log_fh.flush()

    start_params = dict(START_PARAMS)
    start_params["roadNetworkXmlFilePath"] = args.net
    tried: list[str] = [f"python {os.path.basename(__file__)} --port {args.port}"]
    proc: subprocess.Popen[bytes] | None = None
    sim: SocketSim | None = None
    try:
        if args.attach:
            sim = SocketSim(port=args.port, timeout=30.0)
            log(f"[attach] 已连上 127.0.0.1:{args.port}")
        else:
            tried.append(f"{args.java} -Dfile.encoding=UTF-8 -jar {args.jar}（端口 {args.port}）")
            proc, sim = launch_orig(args.java, args.jar, args.port, os.path.join(out_dir, "jar.log"))
            log(f"[launch] 原版已就绪 127.0.0.1:{args.port}（pid={proc.pid}）")
        try:
            docs = run_script("orig", sim, start_params, warmup=args.warmup, log=log)
        except SceneUnavailable as exc:
            tried.append(f"run_script -> {exc}")
            log(f"!! 原版不可用：{exc}")
            write_unavailable(out_dir, tried)
            return 3
        written = write_docs(out_dir, docs)
        checks = sum(len(d.get("checks", {})) for d in docs.values())
        log(f"[done] 写入 {len(written)} 份命令文档、{checks} 条检查项 -> {out_dir}")
        log(f"[done] 哨兵重置次数={docs['_meta']['sentinel_resets']} 总步数={docs['_meta']['steps_total']}")
        for name in sorted(docs):
            if name != "_meta":
                n = len(docs[name]["checks"])
                log(f"  - {name}.json：{n} 条检查项")
        return 0
    except (OSError, SceneUnavailable) as exc:
        tried.append(f"连接/启动失败：{exc!r}")
        log(f"!! 原版不可用：{exc}")
        write_unavailable(out_dir, tried)
        return 3
    finally:
        if sim is not None:
            try:
                sim.close()
            except OSError as exc:
                log(f"    [warn] 关闭连接失败（不影响已落盘结果）：{exc!r}")
        stop_proc(proc)
        log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
