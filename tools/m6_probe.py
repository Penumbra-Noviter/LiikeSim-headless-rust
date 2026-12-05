#!/usr/bin/env python
"""m6_probe.py —— 对**原版** LiikeSim 实测 M6 行人族 5 条 + 非机动车族 5 条命令的真实响应。

用途：为 `tools/golden/m6_people_nmv/m6_people_nmv.json`（T-601d 机械派生）提供**可重建**的
黄金语料来源。本脚本**只采集、不判定**：把原版逐条响应原文落盘，判定归 `tools/m2_parity_diff.py`。
派生自 `tools/m5_probe.py`（`assert_case_order` / 哨兵 / 重连后重 `start` 全部照搬）。

探针设计出处：`.scratch/m6-people-nmv/CONSENSUS.md` §7.1（P1–P37 全表 + 会话前置 + 每例自清理）。

## 本脚本**一个响应字面量都没有**

脚本里不出现任何期望响应串（没有 `"开启仿真成功"`、没有 `"[]"`、没有错误串）。
所有判断都换成**结构判据**：

| 需要判断 | 用的结构判据 | 为什么等价 |
|---|---|---|
| `start` 是否成功 | `getEdgeIdList` 解析后非空 | 原版换道 NPE / 未载入路网时该表为 `[]`（`spike-orig-online.md` §0.2） |
| 行人是否「一步后可见」 | `getPeopleIdList` 解析后是否含本次加的 id | 该命令的语义就是「当前表里的 id 集合」 |
| 某命令是否让原版关连接 | socket 是否读到 EOF（`ConnectionError`） | `ClientHandler` 只捕 `IOException` 之后的必然结果 |

## case 顺序是契约（不是风格）

* 读侧 case（Phase 0/A–E）必须全部排在**中后段的关连接段之前**；
* 关连接类 case（`CLOSING_CASE_IDS`＝P19–P24 / P26–P33）**每条之后立即重连 + 重 `start`**
  （原版的场景随连接一起丢；不重连后续 case 会拿到假空响应）；
* Phase I（P37 `peopleId:"abc"`）**必须绝对最后一例**——它会让该 jar 会话的行人子系统
  永久不可用（`pendingAdds` 永不清空，`simulationRestart` 也不清）。

`run()` 末尾的 `assert_case_order()` 把这三条断言钉在脚本里（可失败）。

## 每例自清理

原版 `start` **不清** `Simulation.pedestrians2`（CONSENSUS §10 否证 14），所以每个加过行人的
phase 结束前都要 `removePeople` 全部本 phase 加过的 id + 一步 `simulationStep`，并抽样
`getPeopleIdList`。不清理则语料不可重放（本实现 `start` = `reset()` 会清空，两边状态对不上）。

## P5/P6 是唯一「若红则停」判据

P5 = `addPeopleXY` 后**立即** `getPeopleIdList`（必须仍为空）；P6 = 紧接的 `simulationStep`。
判据（结构化的，不含字面量）：**P7（step 之后的列表）必须含 P4 加的 id**。
若不成立 ⇒ 写 `stop_condition`（含 P4/P6/P7 原文 + jar console 尾部），
**跳过 Phase C/D/E 与 Phase I**，仍跑完 Phase F/G（D3 取证）与 Phase H，并在 stderr 打
`STOP-CONDITION HIT`。

## 协议坑（`AGENTS.md` §6「原版 jar 起停规程」）

1. 每个新 jar 进程**第一次 `start` 必失败**（`开启仿真失败：null`），本脚本按哨兵重试，不重试会得到
   「未识别车辆类型」的假象；
2. 每次 `simulationStep` 后用 `getEdgeIdList` 做哨兵，`[]` ⇒ 换道 NPE 整场景重置 ⇒ 该段标
   `invalid: scene-reset`；
3. jar 在 CWD 写 `communication_log/` 与 `conf/` ⇒ 启动前 CWD 切到 `runs/`；
4. `-Dfile.encoding=UTF-8` 不能省，否则中文应答 GBK 乱码。

## 用法

    python tools/m6_probe.py                       # 默认端口 7000，跑全部 phase
    python tools/m6_probe.py --phases B,F,G        # 只跑指定 phase（逐 phase 独立重跑）
    python tools/m6_probe.py --port 7001 --out runs/m6_probe.json

退出码：0 采集成功 / 1 采集期异常（此时只落 `<out>.failed.json`，**不落**正式语料）/ 3 环境不可用。
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import socket
import sys
import time
import traceback
from typing import Any, Iterable

__all__ = [
    "DEFAULT_LOG",
    "DEFAULT_NET",
    "DEFAULT_OUT",
    "PHASE_TAGS",
    "CLOSING_CASE_IDS",
    "Probe",
    "assert_case_order",
    "run",
    "main",
]

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from orig_cmd_probe import (  # noqa: E402
    DEFAULT_JAR,
    DEFAULT_JAVA,
    DEFAULT_NET,
    DEFAULT_PORT,
    SceneUnavailable,
    launch_orig,
    stop_proc,
)
from orig_socket_traj import SocketSim  # noqa: E402

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 3

#: `start` 的固定入参（路网由 `--net` 决定；`timeStep` 与既有探针同构）。
PROBE_STEP = 0.1

#: 本批基线路网的**解码形态**（`AGENTS.md` §6 基准数据，勿删；人读 + 本实现对拍都用它）。
NET_DECODED = os.path.join(_ROOT, "runs", "highM_decoded.xml")

#: `start` 实际吃的路网文件 —— 直接用 [`orig_cmd_probe.DEFAULT_NET`]（**唯一默认路径源**，
#: 见 `orig_cmd_probe.py:89-90` 的 docstring：不得在别处复制第二份路径字面量；
#: `m4_probe.py` / `m5_probe.py` 同样走 import）。
#: **jar 只认 base64 包装形态**：传解码后的 `runs/highM_decoded.xml` ⇒ `开启仿真失败：加载路网失败`
#: （4 次重试全失败，见 `.scratch/m6-people-nmv/evidence/jar-console-smoke.log` 与证据 md 的 D-1）。
#: 该 base64 文件解码后与 [`NET_DECODED`] **逐字节相同**（SHA256 相等，`_net_identity()` 自证）
#: ⇒ 路网仍是同一张基线路网，不是换了输入。

#: 采集结果默认落点（**受版本控制**的 `tools/golden/`，不在 `.gitignore` 的 `/runs` 域内）。
DEFAULT_OUT = os.path.join(_ROOT, "tools", "golden", "m6_people_nmv", "orig_responses.json")

#: jar stdout/stderr 默认落点（证据目录，供事后查堆栈）。
DEFAULT_LOG = os.path.join(_ROOT, ".scratch", "m6-people-nmv", "evidence", "jar-console.log")

START_PARAMS: dict[str, Any] = {
    "roadNetworkXmlFilePath": DEFAULT_NET,
    "signalTimingXmlFilePath": "",
    "timeStep": PROBE_STEP,
}

PHASE_TAGS: tuple[str, ...] = ("0", "A", "B", "C", "D", "E", "F", "G", "H", "I")
"""phase 执行顺序（Phase I 必须最后）。"""

#: 会让原版**关闭 socket 连接**的 case id 前缀（CONSENSUS §7.1 Phase F/G）。
#: 每条之后必须重连 + 重 `start`，且它们必须连续排在中后段（`assert_case_order` 钉死）。
CLOSING_CASE_IDS: tuple[str, ...] = (
    "P19", "P20", "P21", "P22", "P23", "P24",
    "P26", "P27", "P28", "P29", "P30", "P31", "P32", "P33",
)

#: 读侧 phase：这些 case 必须全部排在关连接段之前。
READ_PHASES: tuple[str, ...] = ("0", "A", "B", "C", "D", "E")

#: 相位 H（让行可达性，P34–P36）：注入车正前方的行人距离（m）。
P34_DISTANCES: tuple[float, ...] = (3.0, 6.0, 10.0)

#: 相位 H 每例连走多少步（与 TD-16 基线 8 步同量级，取 10 步留余量）。
P34_STEPS = 10

#: 相位 H 的 warm-up 步数：复刻 TD-16 基线的装置（`start` 后 40 步 ⇒ t=4.0 时注入）。
P34_WARMUP = 40

#: 注入车的车型 id（TD-16 基线用的就是 3 = 家用小轿车，maxAccel 7.0 / normSpeed 16.67）。
P34_VEHICLE_TYPE = 3

#: 注入车读取的属性（位置 + 朝向 + 速度轨迹）。
VEH_ATTRS: list[str] = ["speed", "lastSpeed", "acceleration", "position", "xCoordinate",
                        "yCoordinate", "angle"]

#: 行人四属性（P11/P8 的取值口径判别点）。
PED_ATTRS_4: list[str] = ["xCoordinate", "yCoordinate", "zCoordinate", "angle"]


# --------------------------------------------------------------------------- 解析小工具
def parse_java_list(text: Any) -> list[Any] | None:
    """解析 Java `ArrayList.toString()` 文本（`[1, 2]` / `[]`）；不可解析返回 `None`。

    这是**结构性**解析，不含任何响应字面量：返回值只用于「空/非空」「含/不含某 id」两种判断。
    """
    if not isinstance(text, str):
        return None
    body = text.strip()
    if not (body.startswith("[") and body.endswith("]")):
        return None
    inner = body[1:-1].strip()
    if not inner:
        return []
    out: list[Any] = []
    for part in inner.split(","):
        tok = part.strip()
        try:
            out.append(int(tok))
        except ValueError:
            out.append(tok)
    return out


def parse_ids(text: Any) -> list[Any] | None:
    """同 [`parse_java_list`]，但只保留能转成整数的元素（行人/非机动车 id 是 `Integer`）。"""
    items = parse_java_list(text)
    if items is None:
        return None
    return [x for x in items if isinstance(x, int)]


def parse_json(text: Any) -> Any:
    """把原版应答解析成 JSON；不是 JSON 返回 `None`（不抛）。"""
    if not isinstance(text, str):
        return None
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return None


def _num(val: Any) -> float | None:
    """从 JSON 值里取浮点（bool/None/不可解析 → `None`）。"""
    if isinstance(val, bool) or val is None:
        return None
    if isinstance(val, (int, float)):
        return float(val)
    try:
        return float(str(val).strip())
    except (TypeError, ValueError):
        return None


def _tail_text(path: str, lines: int = 80) -> str:
    """读文件末 `lines` 行（jar console 尾部，供 `stop_condition` 存堆栈）。"""
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            data = fh.read().splitlines()
    except OSError as exc:
        return f"<读不到 jar console：{type(exc).__name__}: {exc}>"
    return "\n".join(data[-lines:])


def _request_json(function: str, params: dict | None) -> str:
    """逐字重建**将发出去的请求行**（与 `SocketSim.call` 的 `json.dumps` 同构）。

    取自 `orig_socket_traj.SocketSim.call`：`json.dumps({"clientRequestFunction": …,
    "clientRequestParameter": params or {}})`；键序与序列化参数一致 ⇒ 逐字相同。
    """
    return json.dumps(
        {"clientRequestFunction": function, "clientRequestParameter": params or {}}
    )


def _port_open(host: str = "127.0.0.1", port: int = DEFAULT_PORT, timeout: float = 1.0) -> bool:
    """端口是否还通（收尾证明用：`False` = jar 已退出、端口已释放）。"""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _sha256(data: bytes) -> str:
    """字节串的 SHA256 十六进制（路网身份自证用）。"""
    return hashlib.sha256(data).hexdigest()


def _decode_base64_wrapped(path: str) -> bytes | None:
    """若文件是「整份 base64 包装的 XML」则返回解包字节，否则返回 `None`（原样即 XML）。"""
    try:
        with open(path, "rb") as fh:
            body = fh.read()
    except OSError:
        return None
    text = body.decode("ascii", "ignore").strip()
    if text.startswith("<"):
        return None
    try:
        return base64.b64decode(text, validate=False)
    except Exception:  # noqa: BLE001 - 解不出来就按「不是包装文件」处理
        return None


def _net_identity(jar_readable: str) -> dict[str, Any]:
    """记录路网身份：包装形态是否 base64、解码后与基线解码路网是否**逐字节相同**。

    这是「jar 吃的这个文件」与「`runs/highM_decoded.xml` 是同一张路网」的机械证明，
    不靠人记；两边 SHA256 相等即等价。
    """
    decoded = _decode_base64_wrapped(jar_readable)
    ident: dict[str, Any] = {
        "jar_readable": jar_readable,
        "jar_readable_is_base64_wrapped": decoded is not None,
        "baseline_decoded": NET_DECODED,
    }
    try:
        with open(jar_readable, "rb") as fh:
            ident["jar_readable_sha256"] = _sha256(fh.read())
    except OSError as exc:
        ident["jar_readable_sha256"] = f"<读不到：{exc}>"
    if decoded is not None:
        ident["jar_readable_decoded_sha256"] = _sha256(decoded)
    try:
        with open(NET_DECODED, "rb") as fh:
            base = fh.read()
        ident["baseline_sha256"] = _sha256(base)
    except OSError as exc:
        base = None
        ident["baseline_sha256"] = f"<读不到：{exc}>"
    if decoded is not None and base is not None:
        ident["same_network_as_baseline"] = decoded == base
    return ident


# --------------------------------------------------------------------------- 探针记录器
class Probe:
    """一次原版会话的探针记录器：每 case 存「请求逐字 / 原始响应逐字 / 连接是否存活」。"""

    def __init__(self, sim: SocketSim, net: str, port: int, log_path: str) -> None:
        self.sim = sim
        self.net = net
        self.port = port
        self.log_path = log_path
        self.cases: list[dict[str, Any]] = []
        self.notes: list[str] = []
        self.started = False
        self.stop_condition: dict[str, Any] | None = None
        self.killed = False

    # --- 底层收发 -----------------------------------------------------------
    def _send(self, function: str, params: dict | None) -> tuple[str | None, str, str | None]:
        """发一条请求，返回 `(raw, conn, error)`；连接被对端关闭时 `conn == "CLOSED"`。"""
        try:
            return self.sim.call(function, params or {}), "alive", None
        except Exception as exc:  # 原版关连接 ⇒ 读到 EOF
            return None, "CLOSED", f"{type(exc).__name__}: {exc}"

    def _record(
        self,
        cid: str,
        phase: str,
        function: str,
        params: dict | None,
        raw: str | None,
        conn: str,
        *,
        aux: bool = False,
        error: str | None = None,
        extra: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """把一条 case 追加进记录（`seq` 单调递增 ⇒ 时间戳顺序可事后核对）。"""
        rec: dict[str, Any] = {
            "id": cid,
            "phase": phase,
            "function": function,
            "params": params or {},
            "request_json": _request_json(function, params),
            "raw": raw,
            "conn": conn,
            "closes": cid.startswith(CLOSING_CASE_IDS),
            "aux": aux,
            "seq": len(self.cases) + 1,
            "ts": round(time.time(), 3),
        }
        if conn == "CLOSED":
            rec["eof"] = True
            rec["error"] = error or "ConnectionError"
        if extra:
            rec.update(extra)
        self.cases.append(rec)
        return rec

    # --- 记录型 API ---------------------------------------------------------
    def call(
        self,
        cid: str,
        phase: str,
        function: str,
        params: dict | None = None,
        *,
        aux: bool = False,
        extra: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """发一条命令并记录为一条 case（`aux=True` 标记 setup / 清理 / 哨兵等辅助调用）。"""
        raw, conn, error = self._send(function, params)
        return self._record(cid, phase, function, params, raw, conn,
                            aux=aux, error=error, extra=extra)

    def steps(
        self,
        cid: str,
        phase: str,
        n: int = 1,
        *,
        aux: bool = True,
    ) -> dict[str, Any]:
        """连发 `n` 次 `simulationStep`，聚合成**一条** case（`repeat` + 去重后的响应集合）。"""
        raws: list[str | None] = []
        conn, error = "alive", None
        for _ in range(n):
            raw, conn, error = self._send("simulationStep", None)
            raws.append(raw)
            if conn == "CLOSED":
                break
        distinct = sorted({r for r in raws if r is not None})
        return self._record(
            cid, phase, "simulationStep", None, raws[-1] if raws else None, conn,
            aux=aux, error=error,
            extra={"repeat": len(raws), "distinct_raws": distinct},
        )

    # --- 场景 ---------------------------------------------------------------
    def scene_ready(self, phase: str, tag: str) -> bool:
        """`getEdgeIdList` 哨兵：解析后非空 = 路网表在（未发生整场景重置）。"""
        rec = self.call(tag, phase, "getEdgeIdList", None, aux=True)
        ids = parse_java_list(rec.get("raw"))
        return bool(ids)

    def start_scene(self, phase: str, tag: str) -> str:
        """`start` 重试直到哨兵就绪（新进程第一次必失败，**按哨兵判据而非响应字面量**）。"""
        last: Any = None
        for attempt in (1, 2, 3, 4):
            rec = self.call(f"{tag}_start_{attempt}", phase, "start", START_PARAMS,
                            aux=attempt > 1)
            last = rec.get("raw")
            if self.scene_ready(phase, f"{tag}_sentinel_{attempt}"):
                self.started = True
                return f"就绪（第 {attempt} 次 start 后哨兵非空；该次 raw={last!r}）"
            time.sleep(0.2)
        self.started = False
        return f"未就绪（4 次 start 后哨兵仍为空；最后 raw={last!r}）"

    def ensure_scene(self, phase: str) -> bool:
        """确保场景可用：已就绪则只查一次哨兵，否则走 `start` 重试（逐 phase 独立可跑）。"""
        if self.started and self.scene_ready(phase, f"{phase}_guard"):
            return True
        self.started = False
        note = self.start_scene(phase, f"{phase}_boot")
        self.notes.append(f"Phase {phase} 起场景：{note}")
        return self.started

    def restart(self, phase: str, tag: str) -> str:
        """强制重开一局（Phase H 每例都要「全新一局」以复刻 TD-16 装置）。"""
        self.started = False
        note = self.start_scene(phase, tag)
        self.notes.append(f"{tag} 重开一局：{note}")
        return note

    def reconnect(self, phase: str, after: str) -> str:
        """连接被原版关掉后重连 + 重 `start`（原版场景已随连接丢弃）。"""
        try:
            self.sim._sock.close()  # 对端已关，本地句柄直接释放
        except Exception:  # noqa: BLE001 - 句柄已失效时关闭失败无副作用
            pass
        self.sim = SocketSim(port=self.port, timeout=30.0)
        self.started = False
        note = self.start_scene(phase, f"RC_after_{after}")
        self.notes.append(f"{after} 关连接 ⇒ 重连 + 重 start：{note}")
        return note

    def cleanup_people(self, phase: str, tag: str, ids: Iterable[int]) -> None:
        """本 phase 自清理：`removePeople` 全部 id + 一步 step + 抽样 `getPeopleIdList`。

        原版 `start` 不清 `pedestrians2`（CONSENSUS §10 否证 14）⇒ 不清理语料不可重放。
        """
        ids = list(ids)
        for pid in ids:
            self.call(f"{tag}_remove_{pid}", phase, "removePeople", {"peopleId": str(pid)},
                      aux=True)
        if ids:
            self.steps(f"{tag}_step", phase, 1)
        self.call(f"{tag}_list", phase, "getPeopleIdList", None, aux=True)


# --------------------------------------------------------------------------- 顺序自检
def assert_case_order(cases: list[dict[str, Any]]) -> None:
    """断言三条 case 顺序纪律（脚本级自检，**可失败**）。

    1. 读侧 case（Phase 0/A–E）不得出现在任何中后段（Phase F–I）case 之后；
    2. 每一条**真的关掉了连接**的关连接 case，必须紧跟一个重连 case（id 以 `RC` 开头）；
    3. Phase I（P37 毒化）必须绝对最后一例。

    >>> assert_case_order([{"id": "P1", "phase": "0"}, {"id": "P37", "phase": "I"}])
    >>> assert_case_order([{"id": "P37", "phase": "I"}, {"id": "P1", "phase": "0"}])  # doctest: +IGNORE_EXCEPTION_DETAIL
    Traceback (most recent call last):
    ...
    AssertionError: 读侧 case P1（phase 0）出现在中后段 case P37（phase I）之后 …
    """
    last_tail: dict[str, Any] | None = None
    for rec in cases:
        phase = str(rec.get("phase", ""))
        if phase not in READ_PHASES:
            last_tail = rec
        elif last_tail is not None:
            raise AssertionError(
                f"读侧 case {rec.get('id')}（phase {phase}）出现在中后段 case "
                f"{last_tail.get('id')}（phase {last_tail.get('phase')}）之后 …"
                " 关连接会污染后续读侧响应（拿到假的空场景），顺序必须反过来"
            )

    for i, rec in enumerate(cases):
        if not rec.get("closes") or rec.get("conn") != "CLOSED":
            continue
        nxt = cases[i + 1] if i + 1 < len(cases) else None
        if nxt is None or not str(nxt.get("id", "")).startswith("RC"):
            raise AssertionError(
                f"关连接 case {rec.get('id')} 之后没有紧跟重连（下一条是 "
                f"{nxt.get('id') if nxt else '记录末尾'}）… 后续 case 会拿到假空响应"
            )

    last_phase_i = None
    for i, rec in enumerate(cases):
        if str(rec.get("phase", "")) == "I":
            last_phase_i = i
    if last_phase_i is not None and last_phase_i != len(cases) - 1:
        raise AssertionError(
            f"Phase I 的最后一条 case {cases[last_phase_i].get('id')} 不是记录末尾 "
            f"（后面还有 {len(cases) - 1 - last_phase_i} 条）… "
            "P37 会永久毒化该 jar 会话的行人子系统，必须绝对最后一例"
        )


# --------------------------------------------------------------------------- Phase 实现
def _phase_0(p: Probe) -> None:
    """Phase 0（P1）：环境就绪 + 路网表非空。"""
    p.ensure_scene("0")
    p.call("P1_edge_id_list", "0", "getEdgeIdList")


def _phase_A(p: Probe) -> None:
    """Phase A（P2/P3）：空表形态 + 空格不对称那条错误串。"""
    p.ensure_scene("A")
    p.call("P2_people_list_empty", "A", "getPeopleIdList")
    p.call(
        "P3_single_info_unknown_id",
        "A",
        "getSinglePeopleInfo",
        {"peopleId": "9", "attributes": ["xCoordinate"]},
    )


def _phase_B(p: Probe) -> None:
    """Phase B（P4–P7）：pending 边界 —— 本批唯一「若红则停」的判据。"""
    p.ensure_scene("B")
    added = 1
    p4 = p.call(
        "P4_add_people_1",
        "B",
        "addPeopleXY",
        {"peopleId": str(added), "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0},
    )
    before = p.call("P5_list_before_step", "B", "getPeopleIdList")
    step = p.call("P6_simulation_step", "B", "simulationStep")
    p.scene_ready("B", "P6b_sentinel")
    after = p.call("P7_list_after_step", "B", "getPeopleIdList")

    ids_before = parse_ids(before.get("raw"))
    ids_after = parse_ids(after.get("raw"))
    landed = ids_after is not None and added in ids_after
    immediate = bool(ids_before)
    hit = (not landed) or immediate
    if immediate:
        reason = "P5 非空：addPeopleXY 似乎**立即**落地（与源码的延迟落地契约相反）"
    elif not landed:
        reason = "P7 不含 P4 加的 id：待落地队列未被消化（P6 step 未成功，或 processPendingAdds 抛）"
    else:
        reason = "延迟落地成立（P5 为空、P7 含新 id）"
    p.stop_condition = {
        "hit": hit,
        "reason": reason,
        "added_id": added,
        "p5_ids": ids_before,
        "p7_ids": ids_after,
        "p4_raw": p4.get("raw"),
        "p6_raw": step.get("raw"),
        "p7_raw": after.get("raw"),
    }
    if hit:
        p.stop_condition["jar_console_tail"] = _tail_text(p.log_path, 80)
        p.notes.append(f"STOP-CONDITION HIT：{reason}")
        # 行人落地失败时 removePeople 也无法落地（同一个 step 闸）⇒ 不做自清理，只如实记录
        p.call("B_CLN_list_after_stop", "B", "getPeopleIdList", None, aux=True)
        return
    p.cleanup_people("B", "B_CLN", [added])


def _phase_C(p: Probe) -> None:
    """Phase C（P8/P9）：f32 窄化 + `round_double` vs `round_float` 的两个判别点。"""
    p.ensure_scene("C")
    added = 2
    p.call(
        "P8_add_people_2_big_coords",
        "C",
        "addPeopleXY",
        {"peopleId": str(added), "peopleTypeId": 1, "x": 1000000.05, "y": 1e9, "z": 0,
         "angle": 0},
    )
    p.call("P8b_simulation_step", "C", "simulationStep")
    p.scene_ready("C", "P8c_sentinel")
    p.call(
        "P8d_read_big_coords",
        "C",
        "getSinglePeopleInfo",
        {"peopleId": str(added), "attributes": PED_ATTRS_4},
    )
    p.call("P9_remove_people_2", "C", "removePeople", {"peopleId": str(added)})
    p.call("P9b_simulation_step", "C", "simulationStep")
    p.scene_ready("C", "P9c_sentinel")
    p.cleanup_people("C", "C_CLN", [added])


def _phase_D(p: Probe) -> None:
    """Phase D（P10/P11）：`moveSinglePeople` 的 atan2 值域环绕 + 三处 4 位口径。"""
    p.ensure_scene("D")
    added = 1
    p.call(
        "D_SETUP_add_people_1",
        "D",
        "addPeopleXY",
        {"peopleId": str(added), "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0},
        aux=True,
    )
    p.call("D_SETUP_step", "D", "simulationStep", aux=True)
    p.scene_ready("D", "D_SETUP_sentinel")
    p.call(
        "P10_move_people_1_angle270",
        "D",
        "moveSinglePeople",
        {"peopleId": str(added), "x": 30.5, "y": 40.5, "z": 0, "angle": 270},
    )
    p.call("P10b_simulation_step", "D", "simulationStep")
    p.scene_ready("D", "P10c_sentinel")
    p.call(
        "P11_read_four_attrs",
        "D",
        "getSinglePeopleInfo",
        {"peopleId": str(added), "attributes": PED_ATTRS_4},
    )
    p.cleanup_people("D", "D_CLN", [added])


def _phase_E(p: Probe) -> None:
    """Phase E（P12–P18）：族内失败串 + 五段校验顺序（倒序假设 P18）。"""
    p.ensure_scene("E")
    added = 1
    p.call(
        "E_SETUP_add_people_1",
        "E",
        "addPeopleXY",
        {"peopleId": str(added), "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0},
        aux=True,
    )
    p.call("E_SETUP_step", "E", "simulationStep", aux=True)
    p.scene_ready("E", "E_SETUP_sentinel")
    p.call(
        "P12_add_duplicate_id",
        "E",
        "addPeopleXY",
        {"peopleId": "1", "peopleTypeId": 1, "x": 50.0, "y": 50.0, "z": 0, "angle": 0},
    )
    p.call(
        "P13_move_unknown_id",
        "E",
        "moveSinglePeople",
        {"peopleId": "9", "x": 1.0, "y": 2.0, "z": 0, "angle": 0},
    )
    p.call("P14_remove_unknown_id", "E", "removePeople", {"peopleId": "9"})
    p.call(
        "P15_attrs_is_string",
        "E",
        "getSinglePeopleInfo",
        {"peopleId": "1", "attributes": "x"},
    )
    p.call(
        "P16_attrs_has_nonstring",
        "E",
        "getSinglePeopleInfo",
        {"peopleId": "1", "attributes": ["xCoordinate", 7]},
    )
    p.call(
        "P17_attrs_unknown_name",
        "E",
        "getSinglePeopleInfo",
        {"peopleId": "1", "attributes": ["nope"]},
    )
    p.call(
        "P18_unknown_id_and_bad_attrs",
        "E",
        "getSinglePeopleInfo",
        {"peopleId": "9", "attributes": "x"},
    )
    p.cleanup_people("E", "E_CLN", [added])


def _closing(p: Probe, phase: str, cid: str, function: str, params: dict | None = None) -> None:
    """发一条**预期关连接**的 case；若真的断了就重连 + 重 `start`（顺序纪律第 2 条）。"""
    rec = p.call(cid, phase, function, params)
    if rec.get("conn") == "CLOSED":
        p.reconnect(phase, cid)
    else:
        p.notes.append(f"{cid} 未关连接（与 CONSENSUS §7.1 的期望相反，已如实记录）")


def _phase_F(p: Probe) -> None:
    """Phase F（P19–P25）：行人族 D3 取证 —— 外层解析失败 ⇒ 原版关连接、零响应。"""
    p.ensure_scene("F")
    _closing(p, "F", "P19_add_missing_peopleId", "addPeopleXY",
             {"peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "F", "P20_add_missing_peopleTypeId", "addPeopleXY",
             {"peopleId": "1", "x": 10.5, "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "F", "P21_add_missing_x", "addPeopleXY",
             {"peopleId": "1", "peopleTypeId": 1, "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "F", "P22_add_missing_angle", "addPeopleXY",
             {"peopleId": "1", "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0})
    _closing(p, "F", "P23_add_x_not_number", "addPeopleXY",
             {"peopleId": "1", "peopleTypeId": 1, "x": "abc", "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "F", "P24_add_peopleTypeId_not_number", "addPeopleXY",
             {"peopleId": "1", "peopleTypeId": "abc", "x": 10.5, "y": 20.25, "z": 0, "angle": 0})
    # P25：重连后的会话仍可用（证明 F 段每条都真的断连、且重连可用）
    p.call("P25_people_list_after_reconnect", "F", "getPeopleIdList")


def _phase_G(p: Probe) -> None:
    """Phase G（P26–P33）：非机动车族 5 条 + 三种参数错误 —— 全部预期关连接。"""
    p.ensure_scene("G")
    _closing(p, "G", "P26_get_nonmotor_id_list", "getNonMotorIdList", None)
    _closing(p, "G", "P27_get_single_nonmotor_info", "getSingleNonMotorInfo",
             {"nonMotorId": "1", "attributes": ["xCoordinate"]})
    _closing(p, "G", "P28_add_nonmotor_xy", "addNonMotorXY",
             {"nonMotorId": "1", "nonMotorTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "G", "P29_move_single_nonmotor", "moveSingleNonMotor",
             {"nonMotorId": "1", "x": 30.5, "y": 40.5, "z": 0, "angle": 270})
    _closing(p, "G", "P30_remove_nonmotor", "removeNonMotor", {"nonMotorId": "1"})
    _closing(p, "G", "P31_nonmotor_missing_id", "getSingleNonMotorInfo",
             {"attributes": ["xCoordinate"]})
    _closing(p, "G", "P32_nonmotor_missing_x", "addNonMotorXY",
             {"nonMotorId": "1", "nonMotorTypeId": 1, "y": 20.25, "z": 0, "angle": 0})
    _closing(p, "G", "P33_nonmotor_attrs_is_string", "getSingleNonMotorInfo",
             {"nonMotorId": "1", "attributes": "x"})


def _read_vehicle(p: Probe, phase: str, cid: str, vid: str) -> dict[str, Any]:
    """读注入车的 7 属性（速度轨迹 + 位置 + 朝向），返回解析后的 dict（解析失败给 `{}`）。"""
    rec = p.call(cid, phase, "getSingleVehicleInfo", {"vehicleId": vid, "attributes": VEH_ATTRS})
    val = parse_json(rec.get("raw"))
    return val if isinstance(val, dict) else {}


def _phase_H(p: Probe) -> None:
    """Phase H（P34–P36 + 一条同装置对照）：行人让行的**可达性**（只记录，不断言）。

    装置复刻 TD-16 基线（`.scratch/td-burndown/evidence/probe-orig.md` §TD-16）：
    `start` → 40 步 warm-up → `addVehicle(type 3, edge1, lane1, pos 80)` → 逐 step 读 speed。
    与基线的唯一变量 = 车头正前方 **d ∈ {3, 6, 10} m** 处是否存在 1 个行人
    （`H0_control` 是同装置无行人对照，用来证明「若 speed 序列变化，变量就是行人」）。
    """
    for idx, dist in enumerate((None, *P34_DISTANCES)):
        case_id = "H0_control_no_pedestrian" if dist is None else f"P{33 + idx}_pedestrian_{int(dist)}m"
        tag = case_id.split("_")[0]
        p.ensure_scene("H")
        p.restart("H", f"{tag}_restart")
        p.steps(f"{tag}_warmup", "H", P34_WARMUP)
        vid = f"P_TD16_{tag}"
        p.call(
            f"{tag}_add_vehicle",
            "H",
            "addVehicle",
            {"vehicleId": vid, "vehicleTypeId": P34_VEHICLE_TYPE, "edgeId": 1, "laneId": 1,
             "position": 80.0},
        )
        before = _read_vehicle(p, "H", f"{tag}_veh_before", vid)
        ped_id: str | None = None
        if dist is not None:
            vx, vy, ang = _num(before.get("xCoordinate")), _num(before.get("yCoordinate")), \
                _num(before.get("angle"))
            if vx is None or vy is None or ang is None:
                p.notes.append(f"{case_id} 拿不到注入车的 x/y/angle（raw 见 {tag}_veh_before），"
                               "本例无法布置行人 ⇒ 标 invalid: no-vehicle-pose")
            else:
                rad = ang / 180.0 * math.pi  # Java 原式：Math.toRadians(x) = x/180.0*PI
                px = vx + dist * math.cos(rad)
                py = vy + dist * math.sin(rad)
                ped_id = str(int(dist))
                p.call(
                    f"{tag}_add_people",
                    "H",
                    "addPeopleXY",
                    {"peopleId": ped_id, "peopleTypeId": 1, "x": px, "y": py, "z": 0,
                     "angle": 0},
                    extra={"placed_at": {"x": px, "y": py, "dist_m": dist,
                                         "vehicle_pose": before}},
                )
        # 连走 P34_STEPS 步，每步后读该车 speed（第 0 步 = 行人落地那一步）
        for k in range(P34_STEPS + 1):
            step = p.call(f"{tag}_step_{k}", "H", "simulationStep")
            sentinel_ok = p.scene_ready("H", f"{tag}_sentinel_{k}")
            info = _read_vehicle(p, "H", f"{tag}_speed_{k}", vid)
            p.cases[-1]["trace"] = {"k": k, "speed": _num(info.get("speed")),
                                    "position": _num(info.get("position"))}
            if not sentinel_ok or step.get("conn") == "CLOSED":
                p.cases[-1]["invalid"] = "scene-reset"
                p.notes.append(f"{case_id} 第 {k} 步哨兵 [] ⇒ 整场景重置，本例标 invalid: scene-reset")
                break
        if ped_id is not None:
            p.cleanup_people("H", f"{tag}_CLN", [int(ped_id)])
        p.call(f"{tag}_remove_vehicle", "H", "removeVehicle", {"vehicleId": vid}, aux=True)


def _phase_I(p: Probe) -> None:
    """Phase I（P37，**绝对最后一例**）：`peopleId:"abc"` 的永久毒化。

    会让该 jar 会话的行人子系统永久不可用（`pendingAdds` 永不清空、`simulationRestart`
    也救不回）⇒ 必须最后跑，且跑完只剩 kill。
    """
    p.ensure_scene("I")
    p.call(
        "P37_add_people_nonnumeric_id",
        "I",
        "addPeopleXY",
        {"peopleId": "abc", "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0},
    )
    p.call("P37b_step_1", "I", "simulationStep")
    p.call("P37c_step_2", "I", "simulationStep")
    p.call("P37d_list_after_poison", "I", "getPeopleIdList")
    p.call("P37e_restart", "I", "simulationRestart")
    p.call("P37f_step_after_restart", "I", "simulationStep")
    p.call("P37g_step2_after_restart", "I", "simulationStep")


PHASE_IMPL: dict[str, Any] = {
    "0": _phase_0,
    "A": _phase_A,
    "B": _phase_B,
    "C": _phase_C,
    "D": _phase_D,
    "E": _phase_E,
    "F": _phase_F,
    "G": _phase_G,
    "H": _phase_H,
    "I": _phase_I,
}

#: 命中 P5/P6 停判据后**不再执行**的 phase（A–E 段扩展 + 毒化）。
SKIP_ON_STOP: tuple[str, ...] = ("C", "D", "E", "I")


# --------------------------------------------------------------------------- 主流程
def run(
    port: int,
    net: str,
    out_path: str,
    log_path: str,
    jar: str,
    java: str,
    phases: Iterable[str] | None = None,
) -> int:
    """起 jar → 逐 phase 采集 → 落盘。返回退出码（0 成功 / 1 异常 / 3 环境不可用）。"""
    selected = tuple(phases) if phases else PHASE_TAGS
    unknown = [t for t in selected if t not in PHASE_IMPL]
    if unknown:
        print(f"未知 phase：{unknown}（可选 {PHASE_TAGS}）", file=sys.stderr)
        return EXIT_FAILED

    runs_dir = os.path.join(_ROOT, "runs")
    os.makedirs(runs_dir, exist_ok=True)
    # 相对路径**先**按调用时的 CWD 解析成绝对路径 —— 下面会把 CWD 切到 runs/，
    # 若留相对路径，`tools/golden/...` 会解析成 `runs/tools/golden/...`（写不进去）。
    out_path = os.path.abspath(out_path)
    log_path = os.path.abspath(log_path)
    net = os.path.abspath(net)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    os.makedirs(os.path.dirname(log_path), exist_ok=True)
    if not os.path.exists(net):
        print(f"路网不存在：{net}", file=sys.stderr)
        return EXIT_ENV
    # jar 在 CWD 写 communication_log/ 与 conf/ ⇒ 本进程 CWD 先切到 runs/（AGENTS.md §6）
    os.chdir(runs_dir)

    proc = None
    p: Probe | None = None
    try:
        proc, sim = launch_orig(java, jar, port, log_path)
    except SceneUnavailable as exc:
        # 环境不可用 ⇒ 退出码 3 + UNAVAILABLE.log，**不伪造数据**
        unavail = os.path.join(os.path.dirname(out_path), "UNAVAILABLE.log")
        with open(unavail, "w", encoding="utf-8") as fh:
            fh.write("m6_probe：环境不可用，未采集任何数据（不落伪造语料）\n")
            fh.write(f"java = {java}\njar = {jar}\nport = {port}\nnet = {net}\n")
            fh.write(f"原因：{exc}\n")
        print(f"环境不可用（退出码 {EXIT_ENV}）：{exc}", file=sys.stderr)
        print(f"详见 {unavail}", file=sys.stderr)
        return EXIT_ENV

    started_at = time.time()
    try:
        p = Probe(sim, net, port, log_path)
        for tag in PHASE_TAGS:
            if tag not in selected:
                continue
            if p.stop_condition is not None and p.stop_condition.get("hit") and tag in SKIP_ON_STOP:
                p.notes.append(f"STOP-CONDITION 生效 ⇒ 跳过 Phase {tag}（未执行）")
                continue
            PHASE_IMPL[tag](p)

        # 顺序自检（可失败）：读侧 → 关连接段 → Phase I 最后
        assert_case_order(p.cases)

        doc: dict[str, Any] = {
            "schema": 1,
            "side": "orig",
            "probe": "tools/m6_probe.py",
            "net": net,
            "port": port,
            "step": PROBE_STEP,
            "env": {
                "java": java,
                "jar": jar,
                "cwd_during_run": runs_dir,
                "started_at": round(started_at, 3),
                "finished_at": round(time.time(), 3),
                "phases": list(selected),
                "net_identity": _net_identity(net),
            },
            "stop_condition": p.stop_condition,
            "cases": p.cases,
            "notes": p.notes,
        }
    except Exception:
        traceback.print_exc()
        if p is not None:
            failed = f"{os.path.splitext(out_path)[0]}.failed.json"
            with open(failed, "w", encoding="utf-8") as fh:
                json.dump({"schema": 1, "side": "orig", "partial": True,
                           "net": net, "port": port, "step": PROBE_STEP,
                           "cases": p.cases, "notes": p.notes}, fh,
                          ensure_ascii=False, indent=2)
                fh.write("\n")
            print(f"[failed] 半截证据 -> {failed}", file=sys.stderr)
        stop_proc(proc)
        released = not _port_open("127.0.0.1", port)
        print(f"[cleanup] jar 已 kill，端口 {port} 已释放={released}", file=sys.stderr)
        return EXIT_FAILED
    finally:
        stop_proc(proc)
        if p is not None:
            p.killed = True

    released = not _port_open("127.0.0.1", port)
    doc["final"] = {
        "jar_killed": True,
        "port": port,
        "port_released_after_kill": released,
        "checked_at": round(time.time(), 3),
    }
    with open(out_path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, ensure_ascii=False, indent=2)
        fh.write("\n")
    print(f"[done] {len(p.cases)} cases -> {out_path}")
    print(f"[cleanup] jar 已 kill，端口 {port} 已释放={released}")
    for note in p.notes:
        print(f"  [note] {note}")
    if p.stop_condition and p.stop_condition.get("hit"):
        print("STOP-CONDITION HIT")
        print(f"  reason   : {p.stop_condition.get('reason')}")
        print(f"  P4 raw   : {p.stop_condition.get('p4_raw')!r}")
        print(f"  P6 raw   : {p.stop_condition.get('p6_raw')!r}")
        print(f"  P7 raw   : {p.stop_condition.get('p7_raw')!r}")
    return EXIT_OK


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """CLI 参数（`--port` / `--net` / `--out` / `--log` / `--phases` + 起停路径）。"""
    ap = argparse.ArgumentParser(
        description="对原版 LiikeSim 实测 M6 行人族 + 非机动车族 10 条命令的真实响应",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="原版端口（默认 7000，独占）")
    ap.add_argument("--net", default=DEFAULT_NET, help="路网 XML（写进 start 请求）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="采集结果落点（默认 tools/golden/m6_people_nmv/）")
    ap.add_argument("--log", default=DEFAULT_LOG, help="jar console 落点（默认 .scratch 证据目录）")
    ap.add_argument("--jar", default=DEFAULT_JAR, help="原版 simapp-socket.jar")
    ap.add_argument("--java", default=DEFAULT_JAVA, help="java 可执行文件")
    ap.add_argument(
        "--phases",
        default=",".join(PHASE_TAGS),
        help=f"逗号分隔的 phase 列表（默认全部）：{','.join(PHASE_TAGS)}",
    )
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。返回 0 采集成功 / 1 采集异常 / 3 环境不可用。"""
    args = _parse_args(argv)
    phases = tuple(t.strip() for t in str(args.phases).split(",") if t.strip())
    return run(args.port, args.net, args.out, args.log, args.jar, args.java, phases)


if __name__ == "__main__":
    raise SystemExit(main())
