#!/usr/bin/env python
"""m3_probe.py —— 对**原版** LiikeSim 采集 M3 路段/车道族（8 新 + 2 既有）命令的黄金响应。

为什么需要这个工具
------------------
M3 要逐字复刻原版的路段/车道族协议面，验收靠**逐字**断言原版响应串。有两处源码读法与
客户端读法**冲突**，只能靠真跑原版钉死：

* `vehicleTypeRestriction`：源码是 Gson 序列化 `ArrayList<Integer>` ⇒ 应为 JSON 数组；
  但训练端 `classes.py` 同时写了 `"[]"` 与 `strip("[]").split(",")` 两个分支 ⇒ 说明实际
  回包可能是 Java List 文本。见开放项 O1。
* `timeVehicleAverageSpeed` 的键是整秒还是 10 Hz 浮点。见开放项 O2。

本工具把「10 条命令 + 9 条负例 + 6 个开放项」打成一份可复跑脚本，产物
`tools/golden/m3_roads.json` 入库（受版本控制、可 diff、可 CI 复跑），供
`tools/m3_parity_diff.py` 逐字段对拍。

协议与坑（`AGENTS.md` §6，M1 实测，必须遵守）
---------------------------------------------
1. 起法必须带 `-Dfile.encoding=UTF-8`，不带则中文应答 GBK 乱码。
2. **每个新进程的第一次 `start` 必失败**（`开启仿真失败：null`），重试第二次才成功。
   不重试会得到「未识别车辆类型」的假象。
3. **每次 `simulationStep` 后用 `getEdgeIdList` 做哨兵**：返回 `[]` = 原版换道 NPE 把整
   场景重置了，该段断言必须作废 + 重 `start`。
4. **缺必填键的命令会直接关 socket**：`ClientRequest` 在 `FutureTask` 之外做
   `clientRequestParameter.get(k).toString()`，NPE 冒泡出 `handleClientRequest`，
   `ClientHandler.run` 的 finally 关连接。本工具把「连接被关」当**实测事实**记录
   （`socket_closed: true` + `raw: null` + `note`），随后重连继续 —— 这是本批要测出来的
   事实之一，不是工具失败。
5. **不调用 `getRsuReceivedBsms`**（同样 NPE 关连接）。
6. jar 在**当前工作目录**写 `communication_log/` 与 `conf/` ⇒ CWD 设到 `runs/m3_probe/`。

输出契约
--------
`raw` 存**原始响应串逐字**：只去掉行分帧的换行，不 strip 内部空白、不做 JSON 重排 ——
这是后续逐字断言的唯一依据（若把响应 `json.dumps` 过一遍，O1 的「有无引号」信息就丢了）。

用法::

    python tools/m3_probe.py                     # 本机默认环境，起 jar → 采集 → 落 json → 杀 java
    python tools/m3_probe.py --attach --port 7000  # 连一个已在跑的原版（不负责起停）
    python tools/m3_probe.py --out /tmp/x.json --warmup 50

退出码：0 = 采集完成且自检（AC2/AC3/AC4 形态）全过；3 = 原版不可用（降级路径，写
`unavailable` 文档）；1 = 采集完成但自检不过，或出现未预期异常。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time
from typing import Any, Callable, Sequence

from _spawn import no_window
from orig_socket_traj import SocketSim

__all__ = [
    "DEFAULT_JAVA",
    "DEFAULT_JAR",
    "DEFAULT_NET",
    "DEFAULT_PORT",
    "DEFAULT_OUT",
    "DEFAULT_RUN_DIR",
    "DEFAULT_DECODED_NET",
    "STEP",
    "WARMUP_STEPS",
    "EDGE_ATTRS",
    "LANE_ATTRS",
    "COMMANDS",
    "NEGATIVES",
    "EXTRA_PROBES",
    "SceneUnavailable",
    "SocketClosed",
    "Probe",
    "parse_geom_length",
    "read_route_geom_lengths",
    "classify_restriction",
    "self_check",
    "launch_orig",
    "stop_proc",
    "main",
]

# --------------------------------------------------------------------------- 环境常量（本机事实）
DEFAULT_JAVA = r"D:\Desktop\ai-course\jre\bin\java.exe"
DEFAULT_JAR = r"D:\Desktop\ai-course\simapp-socket.jar"
DEFAULT_NET = (
    r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"
)
DEFAULT_PORT = 7000
DEFAULT_OUT = os.path.join("tools", "golden", "m3_roads.json")
"""黄金语料默认落点：受版本控制的 `tools/golden/`（与 M1/M2 语料同域），不在 `/runs` 域内。"""

DEFAULT_RUN_DIR = os.path.join("runs", "m3_probe")
"""jar 的 CWD：`communication_log/` 与 `conf/` 两个副作用目录会落在这里（`/runs` 已 gitignore）。"""

DEFAULT_DECODED_NET = os.path.join("runs", "highM_decoded.xml")
"""已解码的路网 XML（base64 已剥）——O6 用它算 `<route geom>` 折线长。"""

STEP = 0.1
WARMUP_STEPS = 300
"""预热步数 = 30 s @ 10 Hz：同时满足 O2「跑 30 s 看 `timeVehicleAverageSpeed` 的键集合」。"""

RESET_RETRIES = 3
"""场景重置（换道 NPE）后重建并重跑该段的次数上限。"""

WINDOW_FRAMES = 300
"""O5 的逐帧观察窗（300 帧 = 30 s）：样本取第 10 与第 50 帧，同时给每辆新车定来路。

窗口取 300 而非 60 帧是因为实测该现象**稀疏**（60 帧窗口下 4 次运行有 2 次完全没出现），
短窗口会把「偶尔仍有车进入关闭车道」误判成「绝不进入」。
"""

EDGE_ATTRS: list[str] = [
    "name",
    "haltingNumber",
    "vehicleNumber",
    "vehicleAverageSpeed",
    "laneNumber",
    "timeEntranceVehicleCount",
    "timeExitVehicleTravelTimeList",
    "timeVehicleAverageSpeed",
    "timeVehicleAverageAcceleration",
]
"""路段 9 属性（逐字照抄 `EdgeValueRetrieval.getSingleEdgeInfo` 的 switch 分支）。"""

LANE_ATTRS: list[str] = [
    "haltingNumber",
    "vehicleNumber",
    "vehicleTypeRestriction",
    "isOpen",
    "vehicleAverageSpeed",
    "laneLength",
    "speedLimit",
]
"""车道 7 属性（逐字照抄 `EdgeValueRetrieval.getSingleLaneInfo` 的 switch 分支）。"""

COMMANDS: tuple[str, ...] = (
    "getEdgeIdList",
    "getSingleEdgeInfo",
    "getMultipleEdgesInfo",
    "getAllEdgesInfo",
    "getLaneIdList",
    "getSingleLaneInfo",
    "getAllLanesInfo",
    "setLaneSpeedLimit",
    "setLaneOpen",
    "setLaneVehicleTypeRestriction",
)
"""本批 10 条命令（8 新 + 2 既有校正）；`commands` 的键集必须**恰好**等于它（AC2）。"""

START_PARAMS: dict[str, Any] = {
    "roadNetworkXmlFilePath": DEFAULT_NET,
    "signalTimingXmlFilePath": "",
    "timeStep": STEP,
}
"""`start` 的必填三键：缺任何一个都会让原版 NPE 关连接。"""

NEGATIVES: tuple[dict[str, Any], ...] = (
    {
        "id": "single_edge_missing_attributes",
        "cmd": "getSingleEdgeInfo",
        "params": {"edgeId": 1},
        "expected": "获取路段信息失败：attributes不是列表类型",
        "note": "缺 attributes 但 edgeId 在 ⇒ 不进 NPE 路径，应回错误串",
    },
    {
        "id": "single_edge_unknown_attr",
        "cmd": "getSingleEdgeInfo",
        "params": {"attributes": ["bogus"]},
        "expected": "（工单预期 `未知路段参数请求: bogus`，但缺 edgeId）",
        "note": "工单原样参数缺 edgeId ⇒ 预期 NPE 关连接；真实错误串见 extra_probes",
    },
    {
        "id": "single_edge_edge99",
        "cmd": "getSingleEdgeInfo",
        "params": {"edgeId": 99, "attributes": []},
        "expected": "获取路段信息失败：路段99不存在",
        "note": "空 attributes 列表合法（不是全量语义），但 edgeId 校验在前",
    },
    {
        "id": "single_lane_lane99",
        "cmd": "getSingleLaneInfo",
        "params": {"edgeId": 1, "laneId": 99, "attributes": []},
        "expected": "获取车道信息失败：车道99不存在",
        "note": "校验顺序：路段 → 车道 → attributes",
    },
    {
        "id": "multiple_edges_edge99",
        "cmd": "getMultipleEdgesInfo",
        "params": {"edgeIdList": [1, 99], "attributes": []},
        "expected": "获取路段信息失败：路段[99]不存在",
        "note": "注意 Java ArrayList.toString() 形态（逗号+空格）",
    },
    {
        "id": "multiple_edges_string_list",
        "cmd": "getMultipleEdgesInfo",
        "params": {"edgeIdList": "1,2", "attributes": []},
        "expected": "获取路段信息失败：edgeIdList不是列表类型",
        "note": "字符串不是 List",
    },
    {
        "id": "lane_id_list_edge99",
        "cmd": "getLaneIdList",
        "params": {"edgeId": 99},
        "expected": "获取车道列表失败：路段99不存在",
        "note": "这条的前缀是「获取车道列表失败」，与 getSingleLaneInfo 的「获取车道信息失败」不同",
    },
    {
        "id": "single_lane_attr_non_string",
        "cmd": "getSingleLaneInfo",
        "params": {"attributes": [123]},
        "expected": "（工单预期 `attributes中包含非字符串类型`，但缺 edgeId/laneId）",
        "note": "工单原样参数缺 edgeId ⇒ 预期 NPE 关连接；真实错误串见 extra_probes",
    },
    {
        "id": "set_restriction_string",
        "cmd": "setLaneVehicleTypeRestriction",
        "params": {"vehicleTypeRestriction": "1,2"},
        "expected": "（工单预期 `vehicleTypeRestriction不是列表类型`，但缺 edgeId/laneId）",
        "note": "工单原样参数缺 edgeId ⇒ 预期 NPE 关连接；真实错误串见 extra_probes",
    },
)
"""9 条必须实测的负例（逐字照工单）。**预期串只作对照**：真实值以实测为准。"""

EXTRA_PROBES: tuple[dict[str, Any], ...] = (
    {
        "id": "single_edge_unknown_attr_full",
        "cmd": "getSingleEdgeInfo",
        "params": {"edgeId": 1, "attributes": ["bogus"]},
        "reason": "补齐 edgeId 后取「未知路段参数请求」的真实串（负例 #2 缺键会关连接）",
    },
    {
        "id": "single_lane_attr_non_string_full",
        "cmd": "getSingleLaneInfo",
        "params": {"edgeId": 1, "laneId": 1, "attributes": [123]},
        "reason": "补齐 edgeId/laneId 后取「attributes中包含非字符串类型」的真实串（负例 #8）",
    },
    {
        "id": "set_restriction_string_full",
        "cmd": "setLaneVehicleTypeRestriction",
        "params": {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": "1,2"},
        "reason": "补齐 edgeId/laneId 后取「vehicleTypeRestriction不是列表类型」的真实串（负例 #9）",
    },
    {
        "id": "single_lane_missing_attributes",
        "cmd": "getSingleLaneInfo",
        "params": {"edgeId": 1, "laneId": 1},
        "reason": "车道侧「缺 attributes」的真实串（路段侧已知为 attributes不是列表类型）",
    },
    {
        "id": "all_edges_missing_attributes",
        "cmd": "getAllEdgesInfo",
        "params": {},
        "reason": "全量读缺 attributes 的真实串（决定实现票是否「缺失即报错」）",
    },
    {
        "id": "all_lanes_missing_attributes",
        "cmd": "getAllLanesInfo",
        "params": {},
        "reason": "同上，车道全量侧",
    },
    {
        "id": "multiple_edges_both_missing",
        "cmd": "getMultipleEdgesInfo",
        "params": {"edgeIdList": [1, 99]},
        "reason": "两条不存在的 id + 缺 attributes ⇒ 校验顺序证据（先 edgeIdList 还是先 attributes）",
    },
    {
        "id": "set_speed_edge99",
        "cmd": "setLaneSpeedLimit",
        "params": {"edgeId": 99, "laneId": 1, "speedLimit": 22.5},
        "reason": "写入侧路段不存在的前缀（设置车道限速失败：路段99不存在）",
    },
    {
        "id": "set_open_lane99",
        "cmd": "setLaneOpen",
        "params": {"edgeId": 3, "laneId": 99, "isOpen": 0},
        "reason": "写入侧车道不存在的前缀（设置车道开闭状态失败：车道99不存在）",
    },
)
"""补齐负例 #2/#8/#9 因缺必填键而无法取到的真实错误串（工单允许扩展，不占用 9 条负例键）。"""


# --------------------------------------------------------------------------- 异常
class SceneUnavailable(RuntimeError):
    """原版不可用（起不来、端口不通、`start` 连续失败、重连失败）：走降级路径。"""


class SocketClosed(RuntimeError):
    """原版主动关掉了 socket（缺必填键导致的 NPE 等）：记录事实后重连继续。"""


# --------------------------------------------------------------------------- 几何
_GEOM_NUM = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


def parse_geom_length(geom: str) -> float | None:
    """把路网 `<route geom="[x,y,z;x,y,z;...]">` 算成**折线长**（米）。

    与 `Road.java:83-96` 的 `calculateSegmentProperties` 同口径：相邻点欧氏距离累加。
    少于 2 个点 / 无法解析时返回 `None`（不抛，供 O6 记 `null` + 原因）。
    """
    body = (geom or "").strip()
    if body.startswith("[") and body.endswith("]"):
        body = body[1:-1]
    points: list[tuple[float, float]] = []
    for chunk in body.split(";"):
        nums = _GEOM_NUM.findall(chunk)
        if len(nums) < 2:
            continue
        try:
            points.append((float(nums[0]), float(nums[1])))
        except ValueError:
            return None
    if len(points) < 2:
        return None
    total = 0.0
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        total += math.hypot(x2 - x1, y2 - y1)
    return total


def read_route_geom_lengths(path: str) -> dict[int, float]:
    """读已解码路网 XML，返回 `{roadNo: 折线长}`（不依赖 XML 库，只抠 `<route ... geom="...">`）。"""
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    out: dict[int, float] = {}
    for match in re.finditer(r"<route\b([^>]*)>", text):
        attrs = match.group(1)
        road = re.search(r'roadNo="(\d+)"', attrs)
        geom = re.search(r'geom="([^"]*)"', attrs)
        if road is None or geom is None:
            continue
        length = parse_geom_length(geom.group(1))
        if length is not None:
            out[int(road.group(1))] = round(length, 6)
    return out


def classify_restriction(raw: str) -> str:
    """判定 `vehicleTypeRestriction` 的**回包形态**（O1 的判定器，判据不依赖原串字面）。

    解析 `getSingleLaneInfo` 的原始响应（JSON 对象），看该键的**值类型**：
    列表 ⇒ Gson 把 `ArrayList<Integer>` 序列化成了 JSON 数组；字符串 ⇒ Java List 文本
    被当成字符串发出（训练端 `strip("[]").split(",")` 分支吃的就是它）。
    """
    try:
        doc = json.loads(raw)
    except json.JSONDecodeError:
        return "other"
    if not isinstance(doc, dict) or "vehicleTypeRestriction" not in doc:
        return "other"
    value = doc["vehicleTypeRestriction"]
    if isinstance(value, list):
        return "json_array"
    if isinstance(value, str):
        return "java_list_text"
    return "other"


# --------------------------------------------------------------------------- 探针
class Probe:
    """一次探针会话：协议客户端 + 计数 + 日志。"""

    def __init__(
        self,
        port: int,
        log: Callable[[str], None] = print,
        warmup: int = WARMUP_STEPS,
        start_params: dict[str, Any] | None = None,
    ) -> None:
        self.port = port
        self.log = log
        self.warmup = warmup
        self.start_params = start_params or dict(START_PARAMS)
        self.sim: SocketSim | None = None
        self.steps_total = 0
        self.sentinel_resets = 0
        self.reconnects = 0

    # --- 连接 --------------------------------------------------------------
    def connect(self) -> None:
        """建连（失败抛 [`SceneUnavailable`]）。"""
        try:
            self.sim = SocketSim(port=self.port, timeout=120.0)
        except OSError as exc:
            raise SceneUnavailable(f"连接 127.0.0.1:{self.port} 失败：{exc!r}") from exc

    def reconnect(self) -> None:
        """原版关掉 socket 后重连（同一 jar 进程仍在跑，场景状态不受影响）。"""
        if self.sim is not None:
            try:
                self.sim.close()
            except OSError:
                pass
        last: Exception | None = None
        for _ in range(3):
            try:
                self.sim = SocketSim(port=self.port, timeout=120.0)
                self.reconnects += 1
                self.log("    [reconnect] 已重连")
                return
            except OSError as exc:
                last = exc
                time.sleep(1.0)
        raise SceneUnavailable(f"重连失败：{last!r}")

    # --- 原始调用 ----------------------------------------------------------
    def call(self, cmd: str, params: dict[str, Any] | None = None) -> str:
        """发一条请求，返回**原始响应串**；连接被关时抛 [`SocketClosed`]。"""
        if self.sim is None:
            raise SceneUnavailable("未连接")
        try:
            return self.sim.call(cmd, params or {})
        except (ConnectionError, OSError) as exc:
            raise SocketClosed(f"{cmd} 期间连接断开：{exc!r}") from exc

    def call_safe(self, cmd: str, params: dict[str, Any] | None = None) -> tuple[str | None, str]:
        """同 [`Probe.call`]，但把 [`SocketClosed`] 转成 `(None, 原因)` 并重连。

        返回 `(raw, note)`：`raw is None` 表示**原版关了连接**（缺必填键的 NPE 路径）。
        """
        try:
            return self.call(cmd, params), ""
        except SocketClosed as exc:
            self.log(f"    !! socket 被关闭：{exc}")
            self.reconnect()
            return None, f"该命令导致原版关闭 socket，无串可抄（{exc}）"

    def jcall(self, cmd: str, params: dict[str, Any] | None = None) -> Any:
        """发一条请求并解析 JSON（解析失败/连接关闭返回 `None`）。"""
        raw, _ = self.call_safe(cmd, params)
        if raw is None:
            return None
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return None

    # --- 场景 --------------------------------------------------------------
    def sentinel(self) -> bool:
        """`getEdgeIdList` 哨兵：`True` = 路网表仍在（未发生整场景重置）。"""
        raw, _ = self.call_safe("getEdgeIdList")
        return raw is not None and raw.strip() not in ("[]", "", "null")

    def reset_scene(self, warmup: int | None = None) -> None:
        """`start`（失败重试）→ 推进 warm-up 步 → 校验有车；失败抛 [`SceneUnavailable`]。"""
        last = ""
        for attempt in range(1, 5):
            last = self.call("start", self.start_params)
            self.log(f"    start#{attempt} -> {last!r}")
            if "成功" in last:
                break
            time.sleep(1.5)
        else:
            raise SceneUnavailable(f"start 连续失败，最后一次={last!r}")
        steps = self.warmup if warmup is None else warmup
        if steps:
            self.run_steps_resilient(steps)
        self.log(f"    哨兵 getEdgeIdList -> {self.call('getEdgeIdList').strip()}")
        if not self.jcall("getAllVehiclesInfo", {"attributes": ["edgeId"]}):
            raise SceneUnavailable("warm-up 后仍在网车辆为空")

    def run_steps(self, n: int) -> bool:
        """推进 `n` 步，每步后查哨兵；检测到整场景重置即返回 `False`。"""
        for _ in range(n):
            self.call("simulationStep")
            self.steps_total += 1
            if not self.sentinel():
                self.sentinel_resets += 1
                self.log(f"    !! 哨兵 getEdgeIdList=[] ⇒ 整场景重置（累计 {self.sentinel_resets} 次）")
                return False
        return True

    def run_steps_resilient(self, n: int) -> bool:
        """[`Probe.run_steps`] + 重置后重 `start` 再跑，上限 [`RESET_RETRIES`] 轮。"""
        for attempt in range(1, RESET_RETRIES + 1):
            if self.run_steps(n):
                return True
            self.log(f"    重跑该段（attempt {attempt}/{RESET_RETRIES}）")
            time.sleep(1.0)
            self.reset_scene(0)
        return False

    def step_until(self, predicate: Callable[[], bool], limit: int, what: str) -> bool:
        """逐步推进直到 `predicate()` 为真（每步查哨兵），最多 `limit` 步。"""
        for _ in range(limit):
            if not self.run_steps_resilient(1):
                return False
            if predicate():
                return True
        self.log(f"    [warn] {limit} 步内未等到「{what}」")
        return False

    # --- 车辆快照 ----------------------------------------------------------
    def lane_vehicle_ids(self, edge: int, lane: int) -> list[str]:
        """某车道上**非 transfer**（`pos >= 0` 语义）车辆 id 升序集合。"""
        val = self.jcall(
            "getAllVehiclesInfo",
            {"attributes": ["edgeId", "laneId", "isTransfer"]},
        )
        if not isinstance(val, dict):
            return []
        out: list[str] = []
        for vid, attrs in val.items():
            if not isinstance(attrs, dict):
                continue
            try:
                if int(attrs.get("edgeId", -1)) != edge:
                    continue
                if int(attrs.get("laneId", -1)) != lane:
                    continue
                if int(attrs.get("isTransfer", 0) or 0) == 1:
                    continue
            except (TypeError, ValueError):
                continue
            out.append(vid)
        return sorted(out)


# --------------------------------------------------------------------------- 采集：10 条命令
def _lane_readback(probe: Probe, edge: int, lane: int, attr: str) -> str:
    """对 `(edge, lane)` 回读单个车道属性，返回原始响应串（连接关闭记占位串）。"""
    raw, note = probe.call_safe(
        "getSingleLaneInfo", {"edgeId": edge, "laneId": lane, "attributes": [attr]}
    )
    return raw if raw is not None else f"<socket_closed>{note}"


def collect_commands(probe: Probe) -> dict[str, Any]:
    """采集 10 条命令的请求 + 原始响应（+ 写入命令的立刻回读）。"""
    docs: dict[str, Any] = {}

    def rec(
        name: str,
        params: dict[str, Any],
        after_fn: Callable[[], dict[str, str]] | None = None,
    ) -> None:
        """发一条命令并记录。`after_fn` **在命令送达之后**才求值（回读必须晚于写入）。

        传 dict 而非 callable 会让回读提前到写入之前执行（先前实现踩过：回读值整体错位一格）。
        """
        raw, note = probe.call_safe(name, params)
        entry: dict[str, Any] = {
            "params": params,
            "raw": raw if raw is not None else "",
            "after": after_fn() if after_fn is not None else {},
        }
        if note:
            entry["socket_closed"] = True
            entry["note"] = note
        docs.setdefault(name, {"requests": [], "notes": []})["requests"].append(entry)
        probe.log(f"  [{name}] {json.dumps(params, ensure_ascii=False)} -> {str(raw)[:180]}")

    rec("getEdgeIdList", {})
    rec("getSingleEdgeInfo", {"edgeId": 1, "attributes": EDGE_ATTRS})
    rec("getMultipleEdgesInfo", {"edgeIdList": [1, 2], "attributes": EDGE_ATTRS})
    rec("getAllEdgesInfo", {"attributes": EDGE_ATTRS})
    rec("getLaneIdList", {"edgeId": 1})
    rec("getSingleLaneInfo", {"edgeId": 1, "laneId": 1, "attributes": LANE_ATTRS})
    rec("getAllLanesInfo", {"attributes": LANE_ATTRS})

    # 写入命令：写入 + 立刻回读（回读传 callable，保证时序在写入之后）；末尾复原到 XML 默认
    def rb(attr: str) -> Callable[[], dict[str, str]]:
        """构造「立刻回读 `attr`」的延迟求值器（回读必须晚于写入，见 [`rec`] 的 docstring）。"""
        return lambda: {f"getSingleLaneInfo.{attr}": _lane_readback(probe, 3, 1, attr)}

    rec("setLaneSpeedLimit", {"edgeId": 3, "laneId": 1, "speedLimit": 22.5}, after_fn=rb("speedLimit"))
    docs["setLaneSpeedLimit"]["notes"].append("复原：回写 30.0（XML 默认）")
    rec("setLaneSpeedLimit", {"edgeId": 3, "laneId": 1, "speedLimit": 30.0}, after_fn=rb("speedLimit"))

    rec("setLaneOpen", {"edgeId": 3, "laneId": 1, "isOpen": 0}, after_fn=rb("isOpen"))
    docs["setLaneOpen"]["notes"].append("随后复原 isOpen=1 并回读")
    rec("setLaneOpen", {"edgeId": 3, "laneId": 1, "isOpen": 1}, after_fn=rb("isOpen"))

    rec(
        "setLaneVehicleTypeRestriction",
        {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [1, 2]},
        after_fn=rb("vehicleTypeRestriction"),
    )
    docs["setLaneVehicleTypeRestriction"]["notes"].append("随后复原 [] 并回读")
    rec(
        "setLaneVehicleTypeRestriction",
        {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": []},
        after_fn=rb("vehicleTypeRestriction"),
    )
    return docs


# --------------------------------------------------------------------------- 采集：9 条负例
def collect_negatives(probe: Probe) -> dict[str, Any]:
    """采集 9 条负例；每条前记心跳（`getSimulationTime`），后立刻再记心跳判存活。"""
    out: dict[str, Any] = {}
    for case in NEGATIVES:
        beat_before, _ = probe.call_safe("getSimulationTime")
        raw, note = probe.call_safe(case["cmd"], case["params"])
        beat_after, _ = probe.call_safe("getSimulationTime")
        closed = raw is None or beat_after is None
        entry: dict[str, Any] = {
            "params": case["params"],
            "raw": raw,
            "socket_closed": closed,
            "note": case["note"],
            "expected": case["expected"],
            "heartbeat_before": beat_before,
            "heartbeat_after": beat_after,
        }
        if closed:
            entry["note"] = (
                f"{case['note']}；**该负例导致连接关闭**：心跳 before={beat_before!r}"
                f" / after={beat_after!r} ⇒ 无串可抄，已重连继续"
            )
            if raw is not None:
                entry["raw_before_close"] = raw
        out[case["id"]] = entry
        probe.log(
            f"  [neg:{case['id']}] {case['cmd']} {json.dumps(case['params'], ensure_ascii=False)}"
            f" -> {str(raw)[:180]} | closed={closed}"
        )
    return out


def collect_extras(probe: Probe) -> dict[str, Any]:
    """补齐负例 #2/#8/#9 因缺必填键取不到的真实错误串（不占用 `negatives` 的 9 个键）。"""
    out: dict[str, Any] = {}
    for case in EXTRA_PROBES:
        raw, note = probe.call_safe(case["cmd"], case["params"])
        out[case["id"]] = {
            "cmd": case["cmd"],
            "params": case["params"],
            "raw": raw,
            "socket_closed": raw is None,
            "reason": case["reason"],
            "note": note,
        }
        probe.log(f"  [extra:{case['id']}] -> {str(raw)[:180]}")
    return out


# --------------------------------------------------------------------------- 采集：6 个开放项
def open_item_o1(probe: Probe) -> dict[str, Any]:
    """O1：`vehicleTypeRestriction` 的实际回包形态（JSON 数组 vs Java List 文本）。"""
    probe.call_safe(
        "setLaneVehicleTypeRestriction",
        {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [1, 2]},
    )
    raw, note = probe.call_safe(
        "getSingleLaneInfo",
        {"edgeId": 3, "laneId": 1, "attributes": ["vehicleTypeRestriction"]},
    )
    raw_all, _ = probe.call_safe(
        "getSingleLaneInfo", {"edgeId": 3, "laneId": 1, "attributes": LANE_ATTRS}
    )
    answer = classify_restriction(raw_all or raw or "")
    probe.call_safe(
        "setLaneVehicleTypeRestriction",
        {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": []},
    )
    probe.log(f"  [O1] answer={answer} raw={str(raw)[:180]}")
    return {
        "answer": answer,
        "evidence": raw or "",
        "evidence_all_attrs": raw_all or "",
        "note": note,
    }


def open_item_o2(probe: Probe) -> dict[str, Any]:
    """O2：`timeVehicleAverageSpeed` 的键是整秒还是 10 Hz 浮点（要求已跑满 warmup 步）。"""
    raw, note = probe.call_safe(
        "getSingleEdgeInfo", {"edgeId": 1, "attributes": ["timeVehicleAverageSpeed"]}
    )
    keys: list[str] = []
    if raw:
        try:
            doc = json.loads(raw)
            series = doc.get("timeVehicleAverageSpeed") if isinstance(doc, dict) else None
            if isinstance(series, dict):
                keys = list(series.keys())
        except json.JSONDecodeError:
            keys = []
    int_keys = [k for k in keys if re.fullmatch(r"-?\d+", k)]
    answer = (
        f"键是 10 Hz 浮点（{len(keys)} 键 / 30 s，非整秒 {len(int_keys)} 键）"
        if keys and len(int_keys) < len(keys)
        else f"键是整秒（{len(keys)} 键 / 30 s）"
        if keys
        else "未取到键集合"
    )
    probe.log(f"  [O2] key_count={len(keys)} int_keys={len(int_keys)} keys[:8]={keys[:8]}")
    return {
        "keys": keys,
        "key_count": len(keys),
        "int_key_count": len(int_keys),
        "answer": answer,
        "note": note,
    }


def open_item_o3(probe: Probe) -> dict[str, Any]:
    """O3：`name` 的真实取值（路网 XML 里 5 条 route 的 `name=""`）。"""
    raw, note = probe.call_safe("getSingleEdgeInfo", {"edgeId": 1, "attributes": ["name"]})
    probe.log(f"  [O3] name raw={raw!r}")
    return {"name_raw": raw if raw is not None else "", "note": note}


def open_item_o4(probe: Probe) -> dict[str, Any]:
    """O4：`setLaneSpeedLimit` 对 `-1` / `0` / `1e9` 的反应（源码无任何校验）。"""
    results: list[dict[str, Any]] = []
    for value in (-1.0, 0.0, 1e9):
        raw, note = probe.call_safe(
            "setLaneSpeedLimit", {"edgeId": 3, "laneId": 1, "speedLimit": value}
        )
        readback = _lane_readback(probe, 3, 1, "speedLimit")
        results.append(
            {
                "value": value,
                "raw": raw,
                "socket_closed": raw is None,
                "readback": readback,
                "note": note,
            }
        )
        probe.log(f"  [O4] speedLimit={value} -> {str(raw)[:120]} readback={readback[:80]}")
    restore, _ = probe.call_safe(
        "setLaneSpeedLimit", {"edgeId": 3, "laneId": 1, "speedLimit": 30.0}
    )
    return {
        "results": results,
        "restore_raw": restore,
        "restore_readback": _lane_readback(probe, 3, 1, "speedLimit"),
    }


def open_item_o5(probe: Probe, edge: int = 3, lane: int = 1, limit: int = 900) -> dict[str, Any]:
    """O5：关闭车道后本车道**已有车**的行为（源码推论：不驱逐，车继续前进）。

    除 `vehicle_number` 外还逐样本记 `ids_original_surviving`（关车道那一刻在场的车还剩几个）
    与 `ids_new`（关车道**之后**新出现的车 id）。后者是判定「关闭车道是否仍接纳新车」的
    唯一依据 —— 源码 `Init.initConnection:212` 会在重建连接表时跳过 `!isAvailable` 的
    **目标**车道，推论是「不再有新车上这条车道」；本项实测即检验该推论。

    `entry_trace` 进一步给出每个新车的**来路**（它在这一步之前的 `(edge, lane)`），用于区分
    「从上游边 transfer 进来」与「在本边内换道进来」—— 两种来路的消费点不同
    （`next_conn` vs `first_seen_candidates`），结论不能混为一谈。
    """
    ids = probe.lane_vehicle_ids(edge, lane)
    if not ids:
        probe.step_until(
            lambda: bool(probe.lane_vehicle_ids(edge, lane)), limit, f"路段{edge}车道{lane}有车"
        )
        ids = probe.lane_vehicle_ids(edge, lane)
    baseline: set[str] = set(ids)

    def sample(phase: str, steps: int, got: list[str], **extra: Any) -> dict[str, Any]:
        """构造一条样本：数量 + 原始车存活 + 新出现车 id。"""
        entry: dict[str, Any] = {
            "phase": phase,
            "step": steps,
            "vehicle_number": len(got),
            "ids": got,
            "ids_original_surviving": sorted(baseline & set(got)),
            "ids_new": sorted(set(got) - baseline),
            "time": probe.call_safe("getSimulationTime")[0],
        }
        entry.update(extra)
        return entry

    samples: list[dict[str, Any]] = [sample("before", 0, ids)]
    if not ids:
        probe.log(f"  [O5] {limit} 步内路段{edge}车道{lane}始终无车，开放项记为 null")
        return {"samples": samples, "note": f"{limit} 步内路段{edge}车道{lane}无车，无法观测"}

    set_raw, note = probe.call_safe("setLaneOpen", {"edgeId": edge, "laneId": lane, "isOpen": 0})
    samples.append(sample("after_close", 0, probe.lane_vehicle_ids(edge, lane)))

    def full_snapshot() -> dict[str, tuple[int, int, int]]:
        """`{vehicleId: (edge, lane, isTransfer)}`。

        必须取 `isTransfer`：`lane_vehicle_ids` 把它们排除了（原版把 transfer 车从
        `laneVehicleNum` 移出），若快照不带这个标记，一辆**正在过路口**的车在落位到本车道时
        会被误判成「新进入关闭车道」，而它其实早已在路上。
        """
        val = probe.jcall(
            "getAllVehiclesInfo", {"attributes": ["edgeId", "laneId", "isTransfer"]}
        )
        out: dict[str, tuple[int, int, int]] = {}
        if isinstance(val, dict):
            for vid, attrs in val.items():
                if not isinstance(attrs, dict):
                    continue
                try:
                    out[vid] = (
                        int(attrs["edgeId"]),
                        int(attrs["laneId"]),
                        int(attrs.get("isTransfer", 0) or 0),
                    )
                except (KeyError, TypeError, ValueError):
                    continue
        return out

    # 逐帧推进：每帧都给「本车道新出现的车」定来路，并在第 10 / 50 帧落工单要求的样本。
    # 逐帧而非「跑 50 步再查」是必须的：否则新车的来路帧已经过去，只能看到它已在车道上。
    entry_trace: list[dict[str, Any]] = []
    is_open_seen: set[str] = set()
    closed_at = probe.steps_total
    prev = full_snapshot()
    for frame in range(1, WINDOW_FRAMES + 1):
        if not probe.run_steps_resilient(1):
            break
        cur = full_snapshot()
        for vid in sorted(
            vid for vid, (e, l, t) in cur.items() if e == edge and l == lane and t == 0
        ):
            if vid in baseline or any(t["id"] == vid for t in entry_trace):
                continue
            origin = prev.get(vid)
            entry_trace.append(
                {
                    "id": vid,
                    "frames_since_close": frame,
                    "prev_edge_lane": list(origin[:2]) if origin else None,
                    "prev_was_transfer": (origin[2] == 1) if origin else None,
                    "prev_note": (
                        f"上一步在 (edge={origin[0]}, lane={origin[1]}, "
                        f"isTransfer={origin[2]})"
                        if origin
                        else "上一步不在网（新建）"
                    ),
                    "origin": (
                        "unknown"
                        if origin is None
                        else "transfer_upstream"
                        if origin[2] == 1
                        else "same_edge"
                        if origin[0] == edge
                        else "other_edge"
                    ),
                }
            )
        prev = cur
        readback = probe.jcall(
            "getSingleLaneInfo", {"edgeId": edge, "laneId": lane, "attributes": ["isOpen"]}
        )
        if isinstance(readback, dict) and readback.get("isOpen") is not None:
            is_open_seen.add(str(readback.get("isOpen")))
        if frame in (10, 50):
            samples.append(
                sample(
                    f"+{frame}",
                    frame,
                    probe.lane_vehicle_ids(edge, lane),
                    frames_since_close=probe.steps_total - closed_at,
                )
            )

    restore, restore_note = probe.call_safe(
        "setLaneOpen", {"edgeId": edge, "laneId": lane, "isOpen": 1}
    )
    new_after_close = sorted({vid for s in samples[1:] for vid in s["ids_new"]})
    new_in_window = sorted({t["id"] for t in entry_trace})
    by_origin: dict[str, int] = {}
    for entry in entry_trace:
        by_origin[entry["origin"]] = by_origin.get(entry["origin"], 0) + 1
    finding = (
        f"关闭 (edge={edge}, lane={lane}) 后 {WINDOW_FRAMES} 帧内仍观察到 {len(new_in_window)} 辆车"
        f"进入该车道（按来路：{by_origin or '无'}）。"
        "⇒ 源码推论「关闭车道不再被选为换道目标/下一跳」在本路网实测**不成立**。"
        if new_in_window
        else f"关闭 (edge={edge}, lane={lane}) 后 {WINDOW_FRAMES} 帧内**未**观察到新车进入（与源码推论一致）。"
    )
    probe.log(
        f"  [O5] close={str(set_raw)[:80]} samples="
        + ", ".join(f"{s['phase']}:{s['vehicle_number']}" for s in samples)
        + f" new_after_close={new_after_close} new_in_window={new_in_window} by_origin={by_origin}"
        + f" isOpen_during_window={sorted(is_open_seen)}"
    )
    return {
        "samples": samples,
        "closed_ids_before": ids,
        "ids_new_after_close": new_after_close,
        "entry_trace": entry_trace,
        "entry_trace_window": {
            "frames_since_close": [1, WINDOW_FRAMES],
            "new_ids": new_in_window,
            "by_origin": by_origin,
        },
        "is_open_during_window": sorted(is_open_seen),
        "finding": finding,
        "set_raw": set_raw,
        "restore_raw": restore,
        "note": note or restore_note,
    }


def open_item_o6(probe: Probe, decoded_net: str) -> dict[str, Any]:
    """O6：逐车道 `laneLength`（11 条）与 `<route geom>` 折线长的比对表。"""
    raw, note = probe.call_safe("getAllLanesInfo", {"attributes": ["laneLength"]})
    lanes: list[dict[str, Any]] = []
    geom: dict[int, float] = {}
    geom_note = ""
    if os.path.exists(decoded_net):
        try:
            geom = read_route_geom_lengths(decoded_net)
        except OSError as exc:
            geom_note = f"读 {decoded_net} 失败：{exc!r}"
    else:
        geom_note = f"{decoded_net} 不存在 ⇒ geom_len 记 null"
    if raw:
        try:
            doc = json.loads(raw)
        except json.JSONDecodeError:
            doc = {}
        if isinstance(doc, dict):
            for edge_key in sorted(doc, key=lambda k: int(k)):
                per_lane = doc[edge_key]
                if not isinstance(per_lane, dict):
                    continue
                edge = int(edge_key)
                geom_len = geom.get(edge)
                for lane_key in sorted(per_lane, key=lambda k: int(k)):
                    value = per_lane[lane_key]
                    orig = value.get("laneLength") if isinstance(value, dict) else None
                    delta = (
                        round(float(orig) - geom_len, 6)
                        if isinstance(orig, (int, float)) and geom_len is not None
                        else None
                    )
                    lanes.append(
                        {
                            "edge": edge,
                            "lane": int(lane_key),
                            "orig_laneLength": orig,
                            "geom_len": round(geom_len, 6) if geom_len is not None else None,
                            "delta": delta,
                        }
                    )
    probe.log(
        "  [O6] lanes=" + ", ".join(
            f"e{x['edge']}l{x['lane']}={x['orig_laneLength']}/{x['geom_len']}" for x in lanes
        )
    )
    return {"lanes": lanes, "note": note or geom_note, "geom_source": decoded_net}


# --------------------------------------------------------------------------- 自检（AC2/AC3/AC4）
def _close(a: Any, b: Any) -> bool:
    """数值宽松比较（JSON 回读把 int 变成 float，`0` vs `0.0` 应视为相等）。"""
    if isinstance(a, bool) or isinstance(b, bool):
        return a is b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(float(a) - float(b)) <= 1e-9
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_close(x, y) for x, y in zip(a, b))
    return a == b


def check_write_readbacks(doc: dict[str, Any]) -> list[str]:
    """校验三条写入命令的**回读等于写入值**。

    这条检查是「回读时序」的唯一防线：若回读被提到写入之前求值，值会整体错位一格
    （`22.5` 写成后回读到 `30.0`，复原写 `30.0` 后回读到 `22.5`）—— 形态自检看不出来，
    但会让黄金语料里的 `after` 全部失真。先前实现确实踩过，故保留为常设检查。
    """
    problems: list[str] = []
    pairs = (
        ("setLaneSpeedLimit", "speedLimit", "getSingleLaneInfo.speedLimit"),
        ("setLaneOpen", "isOpen", "getSingleLaneInfo.isOpen"),
        (
            "setLaneVehicleTypeRestriction",
            "vehicleTypeRestriction",
            "getSingleLaneInfo.vehicleTypeRestriction",
        ),
    )
    for cmd, param_key, after_key in pairs:
        for idx, req in enumerate(doc.get("commands", {}).get(cmd, {}).get("requests") or []):
            raw = (req.get("after") or {}).get(after_key)
            if not raw or raw.startswith("<socket_closed>"):
                continue
            try:
                got = json.loads(raw).get(param_key)
            except (json.JSONDecodeError, AttributeError):
                problems.append(f"AC2+：{cmd}[{idx}] 回读不是 JSON：{raw!r}")
                continue
            want = req.get("params", {}).get(param_key)
            if not _close(got, want):
                problems.append(
                    f"AC2+：{cmd}[{idx}] 回读错位——写入 {want!r} 但回读到 {got!r}（回读时序早于写入？）"
                )
    return problems


def self_check(doc: dict[str, Any]) -> list[str]:
    """按 T-301 的 AC2/AC3/AC4 校验产物的**形态**，返回问题清单（空 = 全过）。

    只校形态（键集/长度/类型）+ 写入回读一致性，不校其余语义值 —— 语义值由后续对拍票
    与人工读证据文件承担。
    """
    problems: list[str] = []

    commands = doc.get("commands")
    if not isinstance(commands, dict):
        problems.append("AC2：commands 不是对象")
    else:
        got, want = set(commands), set(COMMANDS)
        if got != want:
            problems.append(f"AC2：commands 键集不等（缺 {sorted(want - got)}，多 {sorted(got - want)}）")
        for name in sorted(got & want):
            requests = commands[name].get("requests") or []
            if not requests:
                problems.append(f"AC2：{name} 无 requests 条目")
                continue
            if not any(isinstance(r.get("raw"), str) and r["raw"] for r in requests):
                problems.append(f"AC2：{name} 的所有 requests.raw 都为空")

    negatives = doc.get("negatives")
    want_neg = {c["id"] for c in NEGATIVES}
    if not isinstance(negatives, dict):
        problems.append("AC3：negatives 不是对象")
    elif set(negatives) != want_neg:
        problems.append(f"AC3：negatives 键集不等（缺 {sorted(want_neg - set(negatives))}）")
    else:
        for key, entry in negatives.items():
            if "raw" not in entry or not (entry["raw"] is None or isinstance(entry["raw"], str)):
                problems.append(f"AC3：negatives[{key}].raw 不是字符串或 null")
            if not isinstance(entry.get("socket_closed"), bool):
                problems.append(f"AC3：negatives[{key}].socket_closed 不是布尔")
            if entry.get("raw") is None and not entry.get("note"):
                problems.append(f"AC3：negatives[{key}].raw 为 null 但无 note")

    items = doc.get("open_items")
    if not isinstance(items, dict) or set(items) != {f"O{i}" for i in range(1, 7)}:
        problems.append("AC4：open_items 不是 O1..O6 六键")
        return problems

    if items["O1"].get("answer") not in ("json_array", "java_list_text", "other"):
        problems.append(f"AC4：O1.answer 非法取值 {items['O1'].get('answer')!r}")
    if not (isinstance(items["O2"].get("key_count"), int) and items["O2"]["key_count"] > 0):
        problems.append(f"AC4：O2.key_count 不是正整数 {items['O2'].get('key_count')!r}")
    if not isinstance(items["O3"].get("name_raw"), str):
        problems.append("AC4：O3.name_raw 不是字符串")
    if not (isinstance(items["O4"].get("results"), list) and len(items["O4"]["results"]) == 3):
        problems.append(f"AC4：O4.results 长度 != 3（{len(items['O4'].get('results') or [])}）")
    samples = items["O5"].get("samples") or []
    if len(samples) < 3:
        problems.append(f"AC4：O5.samples 长度 {len(samples)} < 3")
    for sample in samples:
        if "step" not in sample or "vehicle_number" not in sample:
            problems.append("AC4：O5.samples 某项缺 step/vehicle_number")
            break
    lanes = items["O6"].get("lanes") or []
    if len(lanes) != 11:
        problems.append(f"AC4：O6.lanes 长度 {len(lanes)} != 11")
    for lane in lanes:
        if not all(k in lane for k in ("orig_laneLength", "geom_len", "delta")):
            problems.append("AC4：O6.lanes 某项缺 orig_laneLength/geom_len/delta")
            break

    problems.extend(check_write_readbacks(doc))
    return problems


# --------------------------------------------------------------------------- 原版起停
def launch_orig(
    java: str,
    jar: str,
    port: int,
    work_dir: str,
    log_path: str,
    timeout: float = 120.0,
) -> tuple[subprocess.Popen[bytes], Any]:
    """起原版 jar（CWD = `work_dir`，带 `-Dfile.encoding=UTF-8`）并等端口就绪。"""
    for path, what in ((java, "java 可执行文件"), (jar, "原版 jar")):
        if not os.path.exists(path):
            raise SceneUnavailable(f"{what}不存在：{path}")
    os.makedirs(work_dir, exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    fh = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        [java, "-Dfile.encoding=UTF-8", "-jar", jar],
        cwd=work_dir,
        stdout=fh,
        stderr=subprocess.STDOUT,
        **no_window(),
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            sim = SocketSim(port=port, timeout=120.0)
            return proc, sim
        except OSError:
            if proc.poll() is not None:
                raise SceneUnavailable(f"原版 jar 已退出（exit={proc.returncode}），日志见 {log_path}")
            time.sleep(0.5)
    proc.terminate()
    raise SceneUnavailable(f"原版端口 {port} 在 {timeout:.0f}s 内未就绪，日志见 {log_path}")


def stop_proc(proc: subprocess.Popen[bytes] | None) -> None:
    """收尾杀 java（terminate → wait → kill），失败不静默。"""
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=10)


# --------------------------------------------------------------------------- 落盘
def write_doc(path: str, doc: dict[str, Any]) -> None:
    """写黄金语料（`ensure_ascii=False` + 缩进，便于 diff；不改动任何 `raw` 内容）。"""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, ensure_ascii=False, indent=1)
        fh.write("\n")


def write_unavailable(path: str, reason: str, tried: Sequence[str]) -> None:
    """降级路径：写 `{"schema":1,"side":"orig","unavailable":true,"reason":...}`（**不伪造数据**）。"""
    doc = {
        "schema": 1,
        "side": "orig",
        "unavailable": True,
        "reason": reason,
        "attempts": list(tried),
    }
    write_doc(path, doc)


# --------------------------------------------------------------------------- 入口
def main(argv: list[str] | None = None) -> int:
    """CLI 入口：起原版 → 采集 10 条命令 / 9 条负例 / 6 个开放项 → 落 json → 杀 java。"""
    ap = argparse.ArgumentParser(description="对原版 LiikeSim 采集 M3 路段/车道族黄金响应")
    ap.add_argument("--net", default=DEFAULT_NET, help="路网 XML（写进 start 请求）")
    ap.add_argument("--decoded-net", default=DEFAULT_DECODED_NET, help="已解码路网 XML（O6 算几何长）")
    ap.add_argument("--jar", default=DEFAULT_JAR, help="原版 simapp-socket.jar")
    ap.add_argument("--java", default=DEFAULT_JAVA, help="java 可执行文件")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="原版端口（默认 7000，独占）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="黄金语料输出文件")
    ap.add_argument("--run-dir", default=DEFAULT_RUN_DIR, help="jar 的 CWD（communication_log/conf 落这里）")
    ap.add_argument("--warmup", type=int, default=WARMUP_STEPS, help="预热步数（O2 要求 ≥300）")
    ap.add_argument("--generated", default="", help="语料日期（默认今天 yyyy-mm-dd）")
    ap.add_argument("--attach", action="store_true", help="连一个已在跑的原版（不负责起停）")
    ap.add_argument("--log", default="", help="日志文件路径（默认 <run-dir>/probe.log）")
    args = ap.parse_args(argv)

    os.makedirs(args.run_dir, exist_ok=True)
    log_path = args.log or os.path.join(args.run_dir, "probe.log")
    log_fh = open(log_path, "w", encoding="utf-8")

    def log(msg: str = "") -> None:
        print(msg, flush=True)
        log_fh.write(msg + "\n")
        log_fh.flush()

    start_params = dict(START_PARAMS)
    start_params["roadNetworkXmlFilePath"] = args.net
    tried: list[str] = [f"python {os.path.basename(__file__)} --port {args.port}"]
    proc: subprocess.Popen[bytes] | None = None
    probe = Probe(args.port, log=log, warmup=args.warmup, start_params=start_params)
    try:
        if args.attach:
            probe.connect()
            log(f"[attach] 已连上 127.0.0.1:{args.port}")
        else:
            tried.append(f"{args.java} -Dfile.encoding=UTF-8 -jar {args.jar}（CWD={args.run_dir}）")
            proc, sim = launch_orig(
                args.java, args.jar, args.port, args.run_dir,
                os.path.join(args.run_dir, "jar.log"),
            )
            probe.sim = sim
            log(f"[launch] 原版已就绪 127.0.0.1:{args.port}（pid={proc.pid}）")

        probe.reset_scene()
        log(f"[warmup] {args.warmup} 步完成，t={probe.call('getSimulationTime')}")

        log("[A] 10 条命令")
        commands = collect_commands(probe)
        log("[B] 9 条负例（含心跳存活判定）")
        negatives = collect_negatives(probe)
        log("[C] 补齐负例（缺必填键取不到串的三条）")
        extras = collect_extras(probe)
        log("[D] 6 个开放项")
        open_items = {
            "O1": open_item_o1(probe),
            "O2": open_item_o2(probe),
            "O3": open_item_o3(probe),
            "O4": open_item_o4(probe),
            "O5": open_item_o5(probe),
            "O6": open_item_o6(probe, args.decoded_net),
        }

        doc: dict[str, Any] = {
            "schema": 1,
            "side": "orig",
            "generated": args.generated or time.strftime("%Y-%m-%d"),
            "net": os.path.basename(args.net),
            "warmup_steps": args.warmup,
            "commands": commands,
            "negatives": negatives,
            "extra_probes": extras,
            "open_items": open_items,
            "sentinel_resets": probe.sentinel_resets,
            "steps_total": probe.steps_total,
            "reconnects": probe.reconnects,
        }
        write_doc(args.out, doc)
        problems = self_check(doc)
        log(f"[done] {args.out}：命令 {len(commands)} 条 / 负例 {len(negatives)} 条 / 开放项 {len(open_items)} 项")
        log(f"[done] 哨兵重置={probe.sentinel_resets} 总步数={probe.steps_total} 重连={probe.reconnects}")
        if problems:
            log("!! 自检不过：")
            for problem in problems:
                log(f"   - {problem}")
            return 1
        log("[done] 自检（AC2/AC3/AC4 形态）全过")
        return 0
    except SceneUnavailable as exc:
        tried.append(f"不可用：{exc}")
        log(f"!! 原版不可用：{exc}")
        write_unavailable(args.out, str(exc), tried)
        return 3
    except (OSError, json.JSONDecodeError) as exc:
        tried.append(f"未预期异常：{exc!r}")
        log(f"!! 未预期异常：{exc!r}")
        write_unavailable(args.out, repr(exc), tried)
        return 1
    finally:
        if probe.sim is not None:
            try:
                probe.sim.close()
            except OSError as exc:
                log(f"    [warn] 关闭连接失败：{exc!r}")
        stop_proc(proc)
        log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
