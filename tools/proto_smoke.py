#!/usr/bin/env python
"""M1 车辆实体族 23 条 socket 命令的协议冒烟（真 socket，自起自停）。

用途
----
把「23 条车辆命令在真实 socket 上可用、且返回形态符合客户端契约」变成一条可 CI 化的命令：

1. 自起 `target/release/liikesim-rs.exe serve --net <路网> --port <端口>`（独立端口，不碰 7000/7021）；
2. 就绪探测（连上 + 一次 `getSimulationTime`）；
3. 逐条发 **23 条命令**并断言：成功串**逐字相等** / JSON 键集合 / Java List 文本形态
   （`^\\[.*\\]$` 且不含 `"`）/ Float 文本；
4. 发 **5 条负例**（坏车道、坏 vehicleId、空列表、未知 attribute、`distance <= 0`）断言失败串；
5. 按 PID 树杀进程（`taskkill /F /T /PID`），再用 `netstat -ano | findstr <端口>` 复核端口已释放。

期望值都有独立来源（`CONSENSUS.md` §1 的串原文、路网 XML 的车道宽 `3.5`、Java `List.toString()`
形态），不是「拿实现重算一遍」——所以它能抓到契约漂移；成功串一律**相等**比较，不用「包含」代替。

用法
----
    python tools/proto_smoke.py
    python tools/proto_smoke.py --net "<其它路网.xml>" --port 7033
    python tools/proto_smoke.py --keep-port          # 调试用：不杀服务，打印 PID

退出码
------
0  全部断言通过（结尾打印 `ALL GREEN`）
1  存在断言失败（结尾打印 `FAILED k`，逐条打印「命令 / 期望 / 实际」）
2  环境/启动失败（exe 不在、端口被占、服务未就绪、连接断开、前置命令不符）

日志：`runs/m1_smoke.log`（`runs/` 在 `.gitignore`，不入库），可用 `--log` 改路径；
服务端子进程的输出写到同目录 `m1_smoke_server.log`（不用管道：`--keep-port` 时父进程退出
会关掉读端，而 Rust 的 `println!` 遇 EPIPE 会 panic，那会让「保留的服务」当场自杀）。

口径说明
--------
- **不调用 `getRsuReceivedBsms`**：原版该命令在无 OBU 场景会 NPE 并断连接
  （`spike-orig-online.md` §0.3），本脚本与本批对拍口径一致，不碰它。
- 起子进程前**显式剔除继承的 `LS_*` 环境变量**，验的是默认构建行为。
- 前置状态（要有车、要有可落位的 XY）全部用 `addVehicle` / `addVehicleXY` 自造，
  不依赖真实需求注入的时序。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import socket
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TextIO

__all__ = ["Check", "Fixture", "ProtoSocket", "Smoke", "main"]

# 22 个车辆属性名（`CONSENSUS.md` §1.4 原文，与 `src/vehicle_api.rs::VEHICLE_ATTRS` 同源）。
ALL_ATTRS: list[str] = [
    "speed", "lastSpeed", "acceleration", "isTransfer", "edgeId", "laneId", "position",
    "lateralOffset", "xCoordinate", "yCoordinate", "zCoordinate", "angle", "routeEdgeId",
    "nextEdgeId", "targetLaneIdList", "distance", "length", "width", "maxSpeed", "maxAccel",
    "maxDecel", "vehicleType",
]

# 4 个统计属性名（`CONSENSUS.md` §1.5 原文）。
STAT_ATTRS: list[str] = [
    "edgeTravelTime", "edgeEntranceTime", "edgeAverageSpeed", "edgeAverageAcceleration",
]

# 路网 XML 里每条车道的 `width="3.5"` ⇒ 车辆居中时左右边界垂距各 1.75 m
# （独立来源：`ramp_merge_2_zadao_highM.xml` 的 `<lane ... width="3.5">`）。
HALF_LANE_WIDTH = 1.75

# 前置状态最多推多少步等车（0.1 s/步 ⇒ 至多 600 s 仿真时间，实测数十步即出车）。
MAX_PREP_STEPS = 600

# Java `List.toString()` 形态：`[...]`，空 `[]`。
JAVA_LIST_RE = re.compile(r"^\[.*\]$")

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 2


@dataclass
class Check:
    """一条断言的记录（供逐条 PASS/FAIL 表与日志复用）。"""

    seq: str
    func: str
    expected: str
    actual: str
    ok: bool


@dataclass
class Fixture:
    """前置状态：多车命令的两个对象 + 距离/前推点/摆位命令的锚车及其落位。

    锚车的挑选条件：不在连接器（`isTransfer == 0`）、未换道（`lateralOffset == 0`）、
    `position > 0`。三者分别保证「三距离有定义」「左右对称、中心为 0」「前推点在
    本路网恒 `[]`（假设 A1）」这三条期望值成立。
    """

    v1: str
    v2: str
    info: dict[str, dict[str, Any]]
    anchor: str
    anchor_edge: int
    anchor_lane: int


class ProtoSocket:
    """一请求一响应文本客户端（单行 JSON + `\\n` 分帧，按需累积到换行）。

    与 `tools/orig_socket_traj.py::SocketSim` 同形态的自带实现——那样本工具不依赖另一个
    工具的内部实现，也不假设一次 `recv` 能拿到整条响应（服务端保证「内容 + `\\n`」一次写出，
    但 TCP 仍可能分段）。
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 7033, timeout: float = 60.0) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = b""

    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令并返回响应文本（已去掉行尾换行）。"""
        msg = json.dumps({
            "clientRequestFunction": function,
            "clientRequestParameter": params or {},
        }) + "\n"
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


def _clip(text: str, limit: int = 96) -> str:
    """把过长的响应压成一行，便于表格对齐。"""
    flat = text.replace("\n", "\\n")
    return flat if len(flat) <= limit else flat[: limit - 3] + "..."


def _parses_as_json(text: str) -> bool:
    """`text` 能否被 `json.loads` 解析（Java `List.toString()` 的裸 token 文本应当**不能**）。"""
    try:
        json.loads(text)
    except json.JSONDecodeError:
        return False
    return True


def _repo_root() -> Path:
    """仓库根（`tools/` 的上一级）：日志与默认 exe 都相对它解析。"""
    return Path(__file__).resolve().parents[1]


def _clean_env() -> dict[str, str]:
    """剔除全部 `LS_*` 的环境变量副本（冒烟验的是默认构建行为）。"""
    return {k: v for k, v in os.environ.items() if not k.startswith("LS_")}


def _port_report(port: int) -> tuple[list[str], list[str]]:
    """`netstat -ano` 里「本端口仍被占用」的行，以及字面命中本端口的全部行。

    占用只看**本地地址列**（netstat 第 2 列以 `:<port>` 结尾）——已结束连接的 `TIME_WAIT`
    残留会把 `<port>` 列在**远端地址**列（本地是客户端临时端口），那不是端口被占。
    两者都返回：前者是判据，后者供日志留证（便于按 `findstr <port>` 口径核对）。
    """
    try:
        out = subprocess.run(
            ["netstat", "-ano"], capture_output=True, text=True, timeout=60,
        ).stdout
    except (OSError, subprocess.SubprocessError) as exc:
        return [f"netstat 执行失败: {exc}"], []
    any_re = re.compile(rf":{port}(?:\s|$)")
    local_hits: list[str] = []
    any_hits: list[str] = []
    for raw in out.splitlines():
        line = raw.strip()
        if not any_re.search(line):
            continue
        any_hits.append(line)
        fields = line.split()
        if len(fields) >= 2 and fields[1].endswith(f":{port}"):
            local_hits.append(line)
    return local_hits, any_hits


def _wait_port_free(port: int, timeout: float = 10.0) -> tuple[bool, list[str], list[str]]:
    """轮询直到本端口不再被占用（返回 `(是否释放, 占用行, 字面命中行)`）。"""
    deadline = time.time() + timeout
    local_hits: list[str] = []
    any_hits: list[str] = []
    while True:
        local_hits, any_hits = _port_report(port)
        if not local_hits:
            return True, [], any_hits
        if time.time() >= deadline:
            return False, local_hits, any_hits
        time.sleep(0.25)


def _wait_port_bindable(port: int, timeout: float = 10.0) -> bool:
    """轮询直到端口可绑（幂等重跑时容忍上一次的残留）。

    **仅作辅助信号**：Windows 允许两个进程绑同一 `addr:port`（不做 `SO_EXCLUSIVEADDRUSE`），
    所以「能 bind」不能证明端口空闲，占用判定以 [`_port_in_use`] 的 netstat 结论为准。
    """
    deadline = time.time() + timeout
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind(("127.0.0.1", port))
                return True
            except OSError:
                if time.time() >= deadline:
                    return False
                time.sleep(0.25)


def _port_in_use(port: int) -> list[str]:
    """netstat 里本端口的**非 `TIME_WAIT`** 本地行（= 真被占用：LISTENING/ESTABLISHED/…）。"""
    local_hits, _ = _port_report(port)
    return [line for line in local_hits if "TIME_WAIT" not in line]


def _server_log_path(log_path: Path) -> Path:
    """服务端子进程输出的落盘路径（同目录，`runs/` 已被 gitignore）。

    刻意**不用管道**：`--keep-port` 时父进程退出会关掉管道读端，而 Rust 的 `println!`
    遇 EPIPE 会 panic —— 那会让「保留的服务」当场自杀。落文件对两种模式都安全。
    """
    return log_path.with_name(f"{log_path.stem}_server{log_path.suffix}")


def _start_server(exe: Path, net: Path, port: int, dt: float, sink: TextIO) -> subprocess.Popen[str]:
    """起 `liikesim-rs serve`，输出写到 `sink`（文件句柄），便于日志留证。"""
    cmd = [str(exe), "serve", "--net", str(net), "--dt", str(dt), "--port", str(port)]
    return subprocess.Popen(
        cmd,
        stdout=sink,
        stderr=subprocess.STDOUT,
        env=_clean_env(),
    )


def _kill_tree(pid: int) -> None:
    """按 PID 树强制结束服务进程（`taskkill /F /T /PID`）。"""
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)], capture_output=True, text=True)


def _connect(port: int, timeout: float = 25.0) -> ProtoSocket:
    """等服务起来并连上（就绪探测第一段）。"""
    deadline = time.time() + timeout
    last: Exception | None = None
    while time.time() < deadline:
        try:
            return ProtoSocket(port=port)
        except OSError as exc:
            last = exc
            time.sleep(0.2)
    raise RuntimeError(f"连不上 127.0.0.1:{port}（{last}）")


class Smoke:
    """23 条命令 + 5 条负例的执行器：发请求、断契约、记账。"""

    def __init__(self, client: ProtoSocket, log_path: Path) -> None:
        self._c = client
        self.log_path = log_path
        self.checks: list[Check] = []
        self.lines: list[str] = []

    # ---------------------------------------------------------------- 记账
    def note(self, line: str) -> None:
        """打印并缓存一行输出（缓存用于一次性落日志）。"""
        print(line)
        self.lines.append(line)

    def _record(self, seq: str, func: str, expected: str, actual: str, ok: bool) -> None:
        """登记一条断言并打印一行结果（失败时报告段还会打「命令/期望/实际」三行）。"""
        self.checks.append(Check(seq=seq, func=func, expected=expected, actual=actual, ok=ok))
        flag = "PASS" if ok else "FAIL"
        self.note(f"  {seq:<4} {func:<40} {flag}  {_clip(actual)}")

    def _send(self, func: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令（不记账：供前置状态与需要自行判定的断言使用）。"""
        return self._c.call(func, params or {})

    def _exact(self, seq: str, func: str, params: dict[str, Any], expected: str) -> str:
        """发命令并要求响应与 `expected` **逐字相等**。"""
        actual = self._send(func, params)
        self._record(seq, func, expected, actual, actual == expected)
        return actual

    def _assert(self, seq: str, func: str, expected: str, actual: str, ok: bool) -> None:
        """登记一条**结构型**断言（期望值是一句话的契约描述，不是单一字面量）。"""
        if not ok:
            self.note(f"        [{seq}] 结构不符：expected {expected}")
        self._record(seq, func, expected, actual, ok)

    def fixture(self, seq: str, func: str, params: dict[str, Any] | None, expected: str) -> str:
        """执行一条**前置状态**命令；不符即抛 `RuntimeError`（不计入 23 条断言）。"""
        actual = self._send(func, params)
        mark = "ok" if actual == expected else "MISMATCH"
        self.note(f"[fixture] {seq} {func} -> {_clip(actual)}（{mark}）")
        if actual != expected:
            raise RuntimeError(f"前置命令 {func} 期望 {expected!r}，实际 {actual!r}")
        return actual

    def fail_count(self) -> int:
        """失败断言条数。"""
        return sum(1 for c in self.checks if not c.ok)

    # ---------------------------------------------------------------- 前置
    def prepare(self) -> Fixture:
        """起仿真、推到「≥2 辆车」、选出一辆可用锚车。"""
        t = self._send("getSimulationTime")
        try:
            float(t)
        except ValueError:
            raise RuntimeError(f"服务未就绪：getSimulationTime 返回 {t!r}（应为 Float 文本）")
        self.note(f"[fixture] getSimulationTime -> {t}（就绪）")
        self.fixture("F1", "start", {}, "开启仿真成功")

        ids: list[str] = []
        steps = 0
        for steps in range(1, MAX_PREP_STEPS + 1):
            self._send("simulationStep")
            ids = self._vehicle_ids()
            if len(ids) >= 2:
                break
        if len(ids) < 2:
            raise RuntimeError(f"前置失败：{MAX_PREP_STEPS} 步后仍不足 2 辆车（{ids}）")
        self.note(f"[fixture] 推 {steps} 步得到 {len(ids)} 辆车（多车命令用前两辆）")

        # 候选属性（选锚车 + 多车命令用的车道号都从这里取，避免再发额外请求）
        probe = ids[:8]
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": probe,
                          "attributes": ["edgeId", "laneId", "isTransfer", "lateralOffset", "position"]})
        try:
            info: dict[str, dict[str, Any]] = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"前置 getMultipleVehiclesInfo 非 JSON：{raw!r}（{exc}）")

        anchor = ""
        for vid in probe:
            a = info.get(vid, {})
            if (a.get("isTransfer") == 0 and a.get("lateralOffset") == 0
                    and isinstance(a.get("position"), (int, float)) and a["position"] > 0):
                anchor = vid
                break
        if not anchor:
            # 兜底：自造一辆可控锚车（`position > 0` ⇒ 前推点的 A1 期望值 `[]` 成立）
            anchor = "ANCHOR"
            self.fixture("F2", "addVehicle",
                         {"vehicleId": anchor, "vehicleTypeId": 3,
                          "edgeId": int(info[probe[0]]["edgeId"]),
                          "laneId": int(info[probe[0]]["laneId"]), "position": 20.0},
                         "添加车辆成功")
            self.note(f"[fixture] 无自然车满足锚点条件，已自造锚车 {anchor}")

        fx = Fixture(v1=ids[0], v2=ids[1], info=info, anchor=anchor,
                     anchor_edge=self._int_attr(anchor, "edgeId"),
                     anchor_lane=self._int_attr(anchor, "laneId"))
        self.note(f"[fixture] v1={fx.v1} v2={fx.v2} "
                  f"anchor={fx.anchor}(edge={fx.anchor_edge} lane={fx.anchor_lane})")
        return fx

    # ---------------------------------------------------------------- 23 条命令
    def run_commands(self, fx: Fixture) -> None:
        """逐条跑 23 条命令并断契约（写入 10 / 读取 8 / 增删摆位 5，按共识编号）。"""
        two = [fx.v1, fx.v2]
        lane1 = int(fx.info.get(fx.v1, {}).get("laneId", fx.anchor_lane))
        lane2 = int(fx.info.get(fx.v2, {}).get("laneId", fx.anchor_lane))

        self.note("--- 写入 10 条 ---")
        self._exact("01", "setSingleVehicleSpeed",
                    {"vehicleId": fx.v1, "speed": 12.0}, "设置车辆速度成功")
        self._exact("02", "setMultipleVehiclesSpeed",
                    {"vehicleIdList": two, "speedList": [10.0, 11.0]}, "设置车辆速度成功")
        self._exact("03", "setSingleVehicleAcceleration",
                    {"vehicleId": fx.v1, "acceleration": 1.0}, "设置车辆加速度成功")
        self._exact("04", "setMultipleVehiclesAcceleration",
                    {"vehicleIdList": two, "accelerationList": [1.0, 0.5]}, "设置车辆加速度成功")
        self._exact("05", "setSingleVehicleMaxSpeed",
                    {"vehicleId": fx.v1, "maxSpeed": 20.0}, "设置车辆最大速度成功")
        self._exact("06", "setMultipleVehiclesMaxSpeed",
                    {"vehicleIdList": two, "maxSpeedList": [20.0, 20.0]}, "设置车辆最大速度成功")
        self._exact("07", "setSingleVehicleRoute",
                    {"vehicleId": fx.v1, "route": "1 2 3"}, "设置车辆路径成功")
        self._exact("08", "setMultipleVehiclesRoute",
                    {"vehicleIdList": two, "routeList": ["1 2 3", "2 3 4"]}, "设置车辆路径成功")
        self._exact("09", "setSingleVehicleTargetLane",
                    {"vehicleId": fx.anchor, "laneId": fx.anchor_lane}, "设置车辆目标车道成功")
        self._exact("10", "setMultipleVehiclesTargetLane",
                    {"vehicleIdList": two, "laneIdList": [lane1, lane2]}, "设置车辆目标车道成功")

        self.note("--- 读取 8 条 ---")
        self._check_multiple_info("11", two)
        self._check_java_list("12", "getDepartedVehicleIdList")
        self._check_java_list("13", "getArrivedVehicleIdList")
        self._check_statistics("14")
        self._check_lane_distance("15", "getSingleVehicleDistanceToLaneLeft", fx, "left")
        self._check_lane_distance("16", "getSingleVehicleDistanceToLaneRight", fx, "right")
        self._check_lane_distance("17", "getSingleVehicleDistanceToLaneCenter", fx, "center")
        self._check_forward_points("18", fx)

        self.note("--- 增删摆位 5 条 ---")
        self._run_place_commands(fx)

    def _check_multiple_info(self, seq: str, two: list[str]) -> None:
        """`getMultipleVehiclesInfo`：键集合 == 请求的两个 id，每车恰 22 键，`isTransfer` 是整数。"""
        resp = self._send("getMultipleVehiclesInfo", {"vehicleIdList": two, "attributes": ALL_ATTRS})
        expected = "JSON dict，键 = 请求的 2 个 id，每车 22 键，isTransfer ∈ {0,1}（整数）"
        ok, why = False, ""
        try:
            info = json.loads(resp)
        except json.JSONDecodeError as exc:
            why = f"非 JSON：{exc}"
        else:
            if not isinstance(info, dict):
                why = "不是 dict"
            elif set(info) != set(two):
                why = f"键集合不符：{sorted(info)}"
            elif any(not isinstance(m, dict) or set(m) != set(ALL_ATTRS) for m in info.values()):
                why = f"某车属性键集合不符：{[sorted(m) for m in info.values()][:1]}"
            elif any(not isinstance(m["isTransfer"], int) or isinstance(m["isTransfer"], bool)
                     for m in info.values()):
                why = "isTransfer 不是整数（原版是 Integer，不是 bool）"
            else:
                ok = True
        self._assert(seq, "getMultipleVehiclesInfo", expected if ok else f"{expected}；原因={why}",
                     resp, ok)

    def _check_java_list(self, seq: str, func: str) -> None:
        """Java `List.toString()` 形态：`^\\[.*\\]$` 且**不含引号**（非空时 `json.loads` 必须失败）。"""
        resp = self._send(func)
        expected = '文本 ^\\[.*\\]$ 且不含 "（非空时 json.loads 必须失败）'
        ok = bool(JAVA_LIST_RE.match(resp)) and '"' not in resp
        why = ""
        if not ok:
            why = "形态不符或出现引号（训练端 strip(\"[]\").split(\",\") 会带脏）"
        elif resp != "[]" and _parses_as_json(resp):
            ok, why = False, "非空列表竟然能被 json.loads 解析（应为裸 token）"
        self._assert(seq, func, expected if ok else f"{expected}；原因={why}", resp, ok)

    def _check_statistics(self, seq: str) -> None:
        """`getAllVehiclesStatistics`：`{id: {attr: {edge: 数}}}`，每车恰 4 个属性键。"""
        resp = self._send("getAllVehiclesStatistics", {"attributes": STAT_ATTRS})
        expected = "JSON dict（非空），每车 4 键，每值 {edge: 数}"
        ok, why = False, ""
        try:
            stats = json.loads(resp)
        except json.JSONDecodeError as exc:
            why = f"非 JSON：{exc}"
        else:
            if not isinstance(stats, dict) or not stats:
                why = "不是非空 dict"
            elif any(not isinstance(m, dict) or set(m) != set(STAT_ATTRS) for m in stats.values()):
                why = f"某车统计键集合不符：{[sorted(m) for m in stats.values()][:1]}"
            elif any(not isinstance(d, dict) for m in stats.values() for d in m.values()):
                why = "某属性不是 {edge: 数} 对象"
            elif any(not isinstance(x, (int, float))
                     for m in stats.values() for d in m.values() for x in d.values()):
                why = "某边的值不是数字"
            else:
                ok = True
        self._assert(seq, "getAllVehiclesStatistics", expected if ok else f"{expected}；原因={why}",
                     resp, ok)

    def _check_lane_distance(self, seq: str, func: str, fx: Fixture, side: str) -> None:
        """三距离命令：Float 文本；锚车在车道中心 ⇒ 中心 `0.0`、左右各 `1.75`（车道宽 3.5/2）。"""
        resp = self._send(func, {"vehicleId": fx.anchor, "laneId": fx.anchor_lane})
        want = {"left": HALF_LANE_WIDTH, "right": HALF_LANE_WIDTH, "center": 0.0}[side]
        expected = f"Float 文本，期望值 {want}"
        ok, why = False, ""
        try:
            got = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if abs(got - want) > 1e-6:
                why = f"数值不符：expected {want} actual {got}"
            else:
                ok = True
        self._assert(seq, func, expected if ok else f"{expected}；原因={why}", resp, ok)

    def _check_forward_points(self, seq: str, fx: Fixture) -> None:
        """`getSingleVehicleForwardPathPoints`：本路网每条路只有 1 个几何段 ⇒ `pos>0` 恒 `[]`（假设 A1）。

        形态断言（`^\\[.*\\]$` 且不含引号）始终生效；期望串 `[]` 的依据是 `CONSENSUS.md` §1.2
        的源码事实（`segment.start >= startPosition` 分支），不是本实现的取舍。
        """
        resp = self._send("getSingleVehicleForwardPathPoints",
                          {"vehicleId": fx.anchor, "distance": 50.0})
        expected = "[]（本路网每路仅 1 段，pos>0 时的源码事实）"
        ok = resp == "[]" and bool(JAVA_LIST_RE.match(resp)) and '"' not in resp
        self._assert(seq, "getSingleVehicleForwardPathPoints",
                     expected if ok else f"{expected}；实际={_clip(resp)}", resp, ok)

    # ---------------------------------------------------------------- 增删摆位 5 条
    def _run_place_commands(self, fx: Fixture) -> None:
        """19–23：用自造车 EXT_PRE/EXT_A/EXT_B 与其**运行时读回**的车道中心点做前置。

        坐标全部来自 `xCoordinate/yCoordinate` 读数，不硬编码几何；`EXT_PRE` 与 `EXT_A`
        只在 `position` 上不同（30/60 m，本路网最短路 112 m ⇒ 都在路段内）。
        """
        edge, lane = fx.anchor_edge, fx.anchor_lane
        self.fixture("F3", "addVehicle",
                     {"vehicleId": "EXT_PRE", "vehicleTypeId": 3, "edgeId": edge,
                      "laneId": lane, "position": 60.0}, "添加车辆成功")
        pre_xy = self._xy_of("EXT_PRE")
        self.note(f"[fixture] EXT_PRE 落在 edge={edge} lane={lane} pos=60 → (x={pre_xy[0]}, y={pre_xy[1]})")

        # 19 addVehicle：成功串逐字 + 后置（在网、进 departed 增量表）
        self._exact("19", "addVehicle",
                    {"vehicleId": "EXT_A", "vehicleTypeId": 3, "edgeId": edge,
                     "laneId": lane, "position": 30.0}, "添加车辆成功")
        a_xy = self._xy_of("EXT_A")
        in_list = "EXT_A" in self._vehicle_ids()
        in_departed = "EXT_A" in self._send("getDepartedVehicleIdList")
        self._assert("19b", "addVehicle(后置)",
                     "EXT_A ∈ getVehicleIdList 且 ∈ getDepartedVehicleIdList（外部投放不 step 即可见）",
                     f"in_list={in_list} in_departed={in_departed} xy=({a_xy[0]}, {a_xy[1]})",
                     in_list and in_departed)

        # 20 addVehicleXY：用 EXT_PRE 的车道中心点反解回同一落位
        self._exact("20", "addVehicleXY",
                    {"vehicleId": "EXT_B", "vehicleTypeId": 3, "x": pre_xy[0], "y": pre_xy[1],
                     "z": 0.0, "angle": 0.0}, "添加车辆成功")
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": ["EXT_B"], "attributes": ["edgeId", "laneId", "isTransfer"]})
        try:
            m = json.loads(raw)["EXT_B"]
        except (json.JSONDecodeError, KeyError, TypeError):
            m = {}
        self._assert("20b", "addVehicleXY(后置)",
                     f"XY 反解回 edgeId={edge} laneId={lane} isTransfer=0",
                     raw,
                     m.get("edgeId") == edge and m.get("laneId") == lane and m.get("isTransfer") == 0)

        # 21 moveSingleVehicle：把 EXT_A 搬到 EXT_PRE 处
        self._exact("21", "moveSingleVehicle",
                    {"vehicleId": "EXT_A", "x": pre_xy[0], "y": pre_xy[1], "z": 0.0, "angle": 0.0},
                    "移动车辆成功")

        # 22 moveMultipleVehicles：两车各自搬到一个确定的合法坐标
        self._exact("22", "moveMultipleVehicles",
                    {"vehicleIdList": ["EXT_A", "EXT_B"],
                     "xList": [a_xy[0], pre_xy[0]], "yList": [a_xy[1], pre_xy[1]],
                     "zList": [0.0, 0.0], "angleList": [0.0, 0.0]}, "移动车辆成功")

        # 23 removeVehicle：成功串逐字 + 后置（不在网）
        self._exact("23", "removeVehicle", {"vehicleId": "EXT_B"}, "移除车辆成功")
        still_there = "EXT_B" in self._vehicle_ids()
        self._assert("23b", "removeVehicle(后置)", "EXT_B ∉ getVehicleIdList",
                     f"in_list={still_there}", not still_there)

    # ---------------------------------------------------------------- 5 条负例
    def run_negatives(self, fx: Fixture) -> None:
        """5 条负例：坏车道 / 坏 vehicleId / 空列表（三条命令语义不同）/ 未知 attribute / distance<=0。"""
        self.note("--- 负例 5 条 ---")

        # N1 坏车道（带 edge 编号的那条串：三距离命令）
        self._exact("N1", "getSingleVehicleDistanceToLaneLeft",
                    {"vehicleId": fx.anchor, "laneId": 99},
                    f"获取失败：车辆所在路段{fx.anchor_edge}中不存在车道99")

        # N2 坏 vehicleId
        self._exact("N2", "setSingleVehicleSpeed",
                    {"vehicleId": "NO_SUCH_ID", "speed": 5.0},
                    "设置车辆速度失败：车辆NO_SUCH_ID不在路网中")

        # N3 空列表：三条命令语义不同（speed/accel 算错；maxSpeed 成功；route 亦成功）
        empty: dict[str, Any] = {"vehicleIdList": [], "speedList": [], "accelerationList": [],
                                 "maxSpeedList": [], "routeList": []}
        self._exact("N3a", "setMultipleVehiclesSpeed", empty,
                    "设置车辆速度失败：车辆ID列表和速度列表长度不一致或为空")
        self._exact("N3b", "setMultipleVehiclesAcceleration", empty,
                    "设置车辆加速度失败：车辆ID列表和加速度列表长度不一致或为空")
        self._exact("N3c", "setMultipleVehiclesMaxSpeed", empty, "设置车辆最大速度成功")
        self._exact("N3d", "setMultipleVehiclesRoute", empty, "设置车辆路径成功")

        # N4 未知 attribute（新命令报错，不静默忽略）
        self._exact("N4a", "getMultipleVehiclesInfo",
                    {"vehicleIdList": [fx.v1], "attributes": ["foo"]},
                    "获取车辆信息失败：未知车辆参数请求: foo")
        self._exact("N4b", "getAllVehiclesStatistics", {"attributes": ["foo"]},
                    "获取车辆统计信息失败：未知车辆统计参数请求: foo")

        # N5 distance <= 0（校验先于车辆存在性：故意配一个不存在的 id）
        self._exact("N5", "getSingleVehicleForwardPathPoints",
                    {"vehicleId": "NO_SUCH_ID", "distance": 0.0}, "获取失败：前瞻距离必须大于0")

    # ---------------------------------------------------------------- 小工具
    def _int_attr(self, vid: str, key: str) -> int:
        """读一个整数属性（用作期望串的组成部分，例如 `车辆所在路段{edge}中不存在车道…`）。"""
        raw = self._send("getMultipleVehiclesInfo", {"vehicleIdList": [vid], "attributes": [key]})
        try:
            return int(json.loads(raw)[vid][key])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"读 {vid}.{key} 失败：{raw!r}（{exc}）")

    def _xy_of(self, vid: str) -> tuple[float, float]:
        """读一辆车的当前坐标（用作「必然合法」的 XY 输入）。"""
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": [vid], "attributes": ["xCoordinate", "yCoordinate"]})
        try:
            m = json.loads(raw)[vid]
            return float(m["xCoordinate"]), float(m["yCoordinate"])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"读 {vid} 坐标失败：{raw!r}（{exc}）")

    def _vehicle_ids(self) -> list[str]:
        """读在网车辆 id 列表（`getVehicleIdList` 是既有命令，仅作前置/后置检查）。"""
        try:
            return json.loads(self._send("getVehicleIdList"))
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"getVehicleIdList 返回非 JSON：{exc}")

    # ---------------------------------------------------------------- 报告
    def report(self) -> int:
        """打印逐条表与结论、落日志，返回退出码（0 全绿 / 1 有失败）。"""
        failed = [c for c in self.checks if not c.ok]
        self.note("")
        if failed:
            self.note("================ 失败详情（命令 / 期望 / 实际） ================")
            for c in failed:
                self.note(f"命令：{c.seq} {c.func}")
                self.note(f"期望：{c.expected}")
                self.note(f"实际：{c.actual}")
                self.note("-" * 70)
        total, passed = len(self.checks), len(self.checks) - len(failed)
        self.note("================ 汇总 ================")
        self.note(f"通过 {passed}/{total}（23 条命令 + 后置断言 + 负例）")
        self.note("ALL GREEN" if not failed else f"FAILED {self.fail_count()}")
        self.write_log()
        return EXIT_OK if not failed else EXIT_FAILED

    def write_log(self) -> None:
        """把整段输出落日志（失败也落，便于定位）。"""
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


def _port_arg(text: str) -> int:
    """`--port` 校验：必须是 1..65535 的整数（超范围由 argparse 以退出码 2 拒绝）。"""
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"端口必须是整数：{text!r}")
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f"端口必须在 1..65535：{value}")
    return value


def _dt_arg(text: str) -> float:
    """`--dt` 校验：必须是**正**的有限浮点（0 或负数会让仿真步长失去意义）。"""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"步长必须是数字：{text!r}")
    if not (value > 0.0 and value != float("inf")):
        raise argparse.ArgumentTypeError(f"步长必须为正有限值：{value}")
    return value


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    """命令行参数（默认值指向真实路网与 release exe，但都不是唯一选项）。"""
    ap = argparse.ArgumentParser(
        description="M1 车辆实体族 23 条 socket 命令的协议冒烟（真 socket，自起自停）。",
        epilog="退出码：0 全绿 / 1 有断言失败 / 2 环境或启动失败。",
    )
    ap.add_argument(
        "--net",
        default=r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml",
        help="路网 XML 路径（默认 ramp_merge_2_zadao_highM.xml）",
    )
    ap.add_argument("--port", type=_port_arg, default=7033,
                    help="服务端口（默认 7033，避开原版 7000 与端到端脚本 7021）")
    ap.add_argument("--dt", type=_dt_arg, default=0.1, help="仿真步长（默认 0.1）")
    ap.add_argument("--exe", default="",
                    help="服务端可执行文件（默认 <repo>/target/release/liikesim-rs.exe）")
    ap.add_argument("--log", default="", help="日志路径（默认 <repo>/runs/m1_smoke.log）")
    ap.add_argument("--keep-port", action="store_true",
                    help="调试用：结束时**不**杀服务进程（打印 PID）；默认必杀并复核端口释放")
    return ap.parse_args(argv)


def _tail(path: Path, count: int = 8) -> list[str]:
    """读文件尾部若干行（服务端输出留证用；文件不存在时返回空）。"""
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-count:]
    except OSError as exc:
        return [f"读取 {path} 失败: {exc}"]


def main(argv: list[str] | None = None) -> int:
    """入口：解析参数 → 起服务 → 跑冒烟 → 收尾（杀进程 + 端口复核）→ 退出码。"""
    args = _parse_args(argv)
    root = _repo_root()
    exe = Path(args.exe) if args.exe else root / "target" / "release" / "liikesim-rs.exe"
    net = Path(args.net)
    log_path = Path(args.log) if args.log else root / "runs" / "m1_smoke.log"
    server_log = _server_log_path(log_path)

    if not exe.exists():
        print(f"[env] 找不到服务端可执行文件：{exe}\n      先 cargo build --release，或用 --exe 指定。",
              file=sys.stderr)
        return EXIT_ENV
    if not net.exists():
        print(f"[env] 找不到路网文件：{net}", file=sys.stderr)
        return EXIT_ENV
    busy = _port_in_use(args.port)
    if busy:
        print(f"[env] 端口 {args.port} 已被占用（换 --port，或先停掉占用进程）：", file=sys.stderr)
        for line in busy:
            print(f"      {line}", file=sys.stderr)
        return EXIT_ENV
    if not _wait_port_bindable(args.port):
        print(f"[env] 端口 {args.port} 处于 TIME_WAIT 残留状态，重试后再跑一次。", file=sys.stderr)
        return EXIT_ENV

    print("=" * 78)
    print("T-109 协议冒烟：23 条车辆命令 + 5 条负例（真 socket）")
    print(f"exe={exe}")
    print(f"net={net}")
    print(f"port={args.port}  dt={args.dt}  log={log_path}")
    print("=" * 78)
    dropped = sorted(k for k in os.environ if k.startswith("LS_"))
    if dropped:
        print(f"[env] 已剔除继承的开关环境变量：{dropped}（验默认构建行为）")

    server_log.parent.mkdir(parents=True, exist_ok=True)
    sink = open(server_log, "w", encoding="utf-8")  # noqa: SIM115 - 需跨越整个 run 生命周期
    proc = _start_server(exe, net, args.port, args.dt, sink)
    client: ProtoSocket | None = None
    smoke: Smoke | None = None
    exit_code = EXIT_ENV
    try:
        client = _connect(args.port)
        smoke = Smoke(client, log_path)
        fx = smoke.prepare()
        smoke.run_commands(fx)
        smoke.run_negatives(fx)
        exit_code = smoke.report()
    except (RuntimeError, ConnectionError, OSError) as exc:
        print(f"[env] 冒烟中止：{exc}", file=sys.stderr)
        if smoke is not None:
            smoke.note(f"[env] 冒烟中止：{exc}")
            smoke.write_log()
        exit_code = EXIT_ENV
    finally:
        if args.keep_port:
            if client is not None:
                client.close()
            print(f"[cleanup] --keep-port：保留服务进程 PID={proc.pid}（端口 {args.port} 未复核）")
        else:
            # 先杀进程再关客户端：进程被 /F 结束会让连接直接 RST，客户端侧不留 TIME_WAIT
            # （否则 `netstat -ano | findstr <port>` 会一直看到「远端地址=本端口」的回收残留）。
            _kill_tree(proc.pid)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()
            if client is not None:
                client.close()
            released, busy_lines, any_lines = _wait_port_free(args.port)
            print(f"[cleanup] taskkill /F /T /PID {proc.pid} 已执行；"
                  f"netstat 复核本地端口 {args.port}：{'已释放' if released else '仍被占用'}")
            if any_lines:
                print(f"[cleanup] netstat 字面命中 {len(any_lines)} 行（远端地址列残留不计占用）：")
                for line in any_lines:
                    print(f"          {line}")
            if not released:
                for line in busy_lines:
                    print(f"          {line}")
                if exit_code == EXIT_OK:
                    exit_code = EXIT_FAILED
            if smoke is not None:
                smoke.note(f"[cleanup] pid={proc.pid} killed；本地端口 {args.port} "
                           f"{'已释放' if released else '仍被占用'}；字面命中 {len(any_lines)} 行")
                smoke.write_log()
        sink.close()

    tail = _tail(server_log)
    if tail:
        print(f"[server] 输出尾部（{server_log.name}）：")
        for line in tail:
            print(f"          {line}")
        if smoke is not None:
            smoke.lines.extend("[server] " + ln for ln in tail)
            smoke.write_log()

    print(f"[exit] {exit_code}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
