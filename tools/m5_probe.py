#!/usr/bin/env python
"""m5_probe.py —— 对**原版** LiikeSim 实测 M5 障碍物族 2 条命令的真实响应。

用途：为 `tools/golden/m5_obstacles/m5_obstacles.json` 提供**可重建**的黄金语料来源。
本脚本**只采集、不判定**：把原版逐条响应原文落盘，判定归 `tools/m2_parity_diff.py`。

主体迁自 `.scratch/m5-obstacles/probe_obstacles.py`（M5 设计阶段的临时探针），
并做了常规化：`--port` / `--net` / `--out` / `--log` 参数、环境不可用 ⇒ **退出码 3 +
`UNAVAILABLE.log`**（不伪造数据）、CWD 切到 `runs/`（jar 会在 CWD 写 `communication_log/`
与 `conf/`）。

覆盖的探针点
------------
| id | 命令 | 探针内容 |
|---|---|---|
| P1 | `getAllObstaclesInfo` | 空障碍物列表 + 合法 `attributes` ⇒ `{}` |
| P2 | `getAllObstaclesInfo` | 空列表 + **未知属性** ⇒ 零校验（`{}`） |
| P3 | `getAllObstaclesInfo` | `attributes` 非 List（字符串 / 数字）⇒ 族前缀串 |
| P4 | `getAllObstaclesInfo` | `attributes` 含非字符串元素 ⇒ 族前缀串 |
| P5 | `addObstacle` | 合法 `落石` ⇒ 成功串 |
| P9 | `getAllObstaclesInfo` | 加 1 块后回读三属性（含 `obstaclePoints` 形态） |
| P10/P11 | `addObstacle` ×2 + 回读 | id 恒 `Rock_0` ⇒ Map 顶替（只剩 1 键、值为第 2 块） |
| P6/P7 | `addObstacle` | `塌方` / 未知 `type` ⇒ 两条族前缀串 |
| P8a–P8d | `addObstacle` | 缺 `size` / `size="abc"` / 缺 `x` / 缺 `y` ⇒ **关连接** |
| P12/P12b | `addObstacle` + 回读 | 负坐标原样回传（零坐标变换）|

**case 顺序是契约，不是风格**（票面「高不确定实现点」第 3 条）：
`P8*` 会让原版**关闭 socket 连接**（实测 4/4），因此所有「关连接」类 case 必须排在
所有「读侧」case **之后**，且每条之后重连 + 重 `start`；否则后续用例会拿到假空响应。
`run()` 末尾的 `assert_case_order()` 把这条顺序断言钉在脚本里（可失败）。

协议坑（`AGENTS.md` §6 原版 jar 起停规程）
------------------------------------------
1. 每个新 jar 进程**第一次 `start` 必失败**（`开启仿真失败：null`），重试第二次。
2. `Float.parseFloat` 在外层 ⇒ 缺 `size` 等**关连接**；每次这类探针后要重连 + 重 `start`。
3. jar 在 CWD 写 `communication_log/` 与 `conf/` ⇒ 启动前 CWD 切到 `runs/`。
4. `-Dfile.encoding=UTF-8` 不能省，否则中文应答 GBK 乱码。

用法
----
    python tools/m5_probe.py                          # 默认端口 7000，落 tools/golden/m5_obstacles/orig_responses.json
    python tools/m5_probe.py --port 7001 --out runs/m5_probe.json

退出码：0 采集成功 / 1 采集期异常 / 3 环境不可用（jar 或 java 缺失、端口不可用）
—— 3 时写 `UNAVAILABLE.log` 说明试过什么，**绝不**落半截或伪造的 json。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback

__all__ = ["Probe", "assert_case_order", "main", "run"]

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from orig_cmd_probe import (  # noqa: E402
    DEFAULT_JAVA,
    DEFAULT_JAR,
    DEFAULT_NET,
    DEFAULT_PORT,
    SceneUnavailable,
    launch_orig,
    stop_proc,
)
from orig_socket_traj import SocketSim  # noqa: E402

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 3

#: 采集结果默认落点（**受版本控制**的 `tools/golden/`，不在 `.gitignore` 的 `/runs` 域内）。
DEFAULT_OUT = os.path.join(_ROOT, "tools", "golden", "m5_obstacles", "orig_responses.json")

#: jar 日志默认落点（`runs/` 下的临时产物，**不入库**）。
DEFAULT_LOG = os.path.join(_ROOT, "runs", "m5_probe_jar.log")

#: `start` 的固定入参（与既有探针同构；路网由 `--net` 决定）。
PROBE_STEP = 0.1

#: 会让原版**关闭连接**的 case id 前缀（必须排在全部读侧 case 之后）。
CLOSING_CASE_PREFIXES: tuple[str, ...] = ("P8",)


class Probe:
    """一次原版会话的探针记录器：每 case 存请求 / 原始响应 / 连接是否存活。"""

    def __init__(self, sim: SocketSim, net: str, port: int) -> None:
        self.sim = sim
        self.net = net
        self.port = port
        self.cases: list[dict] = []
        self.notes: list[str] = []

    def start(self) -> str:
        """`start` 重试至成功（第一次必失败是原版缺陷，实测需重试）。"""
        raw = ""
        for attempt in (1, 2, 3):
            raw = self.sim.call(
                "start",
                {
                    "roadNetworkXmlFilePath": self.net,
                    "signalTimingXmlFilePath": "",
                    "timeStep": PROBE_STEP,
                },
            )
            if raw == "开启仿真成功":
                return f"start ok on attempt {attempt}"
            time.sleep(0.2)
        return f"start FAILED after 3 attempts: {raw!r}"

    def case(self, cid: str, function: str, params: dict | None) -> dict:
        """发一条命令，记录原始响应；连接断开时记录并重连。"""
        rec: dict = {"id": cid, "function": function, "params": params}
        try:
            rec["raw"] = self.sim.call(function, params)
            rec["conn"] = "alive"
        except Exception as exc:  # 缺必填键 ⇒ 原版关连接（实测 P8a–P8d）
            rec["raw"] = None
            rec["conn"] = "CLOSED"
            rec["error"] = f"{type(exc).__name__}: {exc}"
        self.cases.append(rec)
        return rec

    def reconnect(self) -> str:
        """连接被原版关掉后重连 + 重 `start`（原版的场景已随连接丢弃）。"""
        try:
            self.sim._sock.close()  # 连接已被对端关闭，本地句柄直接释放
        except Exception as exc:  # 对端已关 ⇒ 本地 close 可能报错，但**必须留痕**
            print(f"[warn] 旧连接句柄释放失败（不影响后续重连）：{exc!r}", file=sys.stderr)
        self.sim = SocketSim(port=self.port, timeout=30.0)
        return self.start()


def assert_case_order(cases: list[dict]) -> None:
    """断言**所有关连接类 case 都排在所有非关连接 case 之后**（票面第 3 条）。

    这是脚本级的自检，不是风格约束：`P8*` 会把原版 socket 关掉，若它排在读侧 case 之前，
    后续 case 会拿到「连接刚被重开、场景未 start」的**假空响应**，把黄金值污染成 `{}`。

    >>> assert_case_order([{"id": "P1"}, {"id": "P8a"}])      # 合法
    >>> assert_case_order([{"id": "P8a"}, {"id": "P1"}])      # doctest: +IGNORE_EXCEPTION_DETAIL
    Traceback (most recent call last):
    ...
    AssertionError: 关连接类 case P8a 出现在非关连接 case P1 之前 …
    """
    def closes(cid: str) -> bool:
        """该 case 是否属于「会让原版关连接」的一类（按 id 前缀判定）。"""
        return cid.startswith(CLOSING_CASE_PREFIXES)

    seen_open_after_close: str | None = None
    last_closing: str | None = None
    for rec in cases:
        cid = str(rec.get("id", ""))
        if closes(cid):
            last_closing = cid
        elif last_closing is not None and seen_open_after_close is None:
            seen_open_after_close = cid
    if seen_open_after_close is not None:
        raise AssertionError(
            f"关连接类 case {last_closing} 出现在非关连接 case {seen_open_after_close} 之前 …"
            " 关连接会污染后续读侧响应（拿到假的空场景），顺序必须反过来"
        )


def run(port: int, net: str, out_path: str, log_path: str, jar: str, java: str) -> int:
    """起 jar → 逐 case 采集 → 落盘。返回退出码（0 成功 / 1 异常 / 3 环境不可用）。"""
    runs_dir = os.path.join(_ROOT, "runs")
    os.makedirs(runs_dir, exist_ok=True)
    # 相对路径**先**按调用时的 CWD 解析成绝对路径 —— 下面会把 CWD 切到 runs/，
    # 若留相对路径，`tools/golden/...` 会解析成 `runs/tools/golden/...`（写不进去）。
    out_path = os.path.abspath(out_path)
    log_path = os.path.abspath(log_path)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    # jar 在 CWD 写 communication_log/ 与 conf/ ⇒ 本进程 CWD 先切到 runs/（AGENTS.md §6）
    os.chdir(runs_dir)

    proc = None
    try:
        proc, sim = launch_orig(java, jar, port, log_path)
    except SceneUnavailable as exc:
        # 环境不可用 ⇒ 退出码 3 + UNAVAILABLE.log，**不伪造数据**（票面「不得使用」第 5 条）
        unavail = os.path.join(os.path.dirname(out_path), "UNAVAILABLE.log")
        os.makedirs(os.path.dirname(unavail), exist_ok=True)
        with open(unavail, "w", encoding="utf-8") as fh:
            fh.write("m5_probe：环境不可用，未采集任何数据（不落伪造语料）\n")
            fh.write(f"java = {java}\njar = {jar}\nport = {port}\nnet = {net}\n")
            fh.write(f"原因：{exc}\n")
        print(f"环境不可用（退出码 {EXIT_ENV}）：{exc}", file=sys.stderr)
        print(f"详见 {unavail}", file=sys.stderr)
        return EXIT_ENV

    try:
        p = Probe(sim, net, port)
        p.notes.append(p.start())

        # ---- 读侧四形态（空列表）----
        p.case("P1_empty_valid_attrs", "getAllObstaclesInfo", {"attributes": ["obstacleType"]})
        p.case(
            "P2_empty_unknown_attr",
            "getAllObstaclesInfo",
            {"attributes": ["obstacleType", "未知属性X"]},
        )
        p.case("P3a_attrs_is_string", "getAllObstaclesInfo", {"attributes": "obstacleType"})
        p.case("P3b_attrs_is_number", "getAllObstaclesInfo", {"attributes": 123})
        p.case("P4_attrs_has_nonstring", "getAllObstaclesInfo", {"attributes": ["obstacleType", 5]})
        # 缺 attributes 键（`CONSENSUS.md` §5.2 U2：源码推断，本点把它实测掉）
        p.case("P13_missing_attrs", "getAllObstaclesInfo", {})

        # ---- 加 1 块落石 + 三属性回读 ----
        p.case("P5_add_rock", "addObstacle", {"type": "落石", "size": 5.0, "x": 100.0, "y": 200.0})
        p.case(
            "P9_read_after_1_rock",
            "getAllObstaclesInfo",
            {"attributes": ["obstacleType", "obstaclePoints", "obstacleCenterPoint"]},
        )
        p.case("P9b_read_type_only", "getAllObstaclesInfo", {"attributes": ["obstacleType"]})

        # ---- 第 2 块落石 ⇒ id 顶替（列表 2 项 / Map 1 键）----
        p.case("P10_add_rock2", "addObstacle", {"type": "落石", "size": 3.0, "x": 500.0, "y": 600.0})
        p.case("P11_read_after_2_rocks", "getAllObstaclesInfo", {"attributes": ["obstacleCenterPoint"]})

        # ---- 失败路径（不关连接，可直接连着发）----
        p.case("P6_add_collapse", "addObstacle", {"type": "塌方", "size": 5.0, "x": 1.0, "y": 2.0})
        p.case("P7_add_unknown_type", "addObstacle", {"type": "陨石", "size": 5.0, "x": 1.0, "y": 2.0})

        # ---- 负坐标原样（零坐标变换）----
        p.case(
            "P12_add_rock_then_center",
            "addObstacle",
            {"type": "落石", "size": 1.0, "x": -12.5, "y": 34.25},
        )
        p.case("P12b_read_center", "getAllObstaclesInfo", {"attributes": ["obstacleCenterPoint"]})

        # ---- 关连接类：**必须放在全部读侧 case 之后**（见 assert_case_order）----
        for cid, params in (
            ("P8a_missing_size", {"type": "落石", "x": 1.0, "y": 2.0}),
            ("P8b_size_not_number", {"type": "落石", "size": "abc", "x": 1.0, "y": 2.0}),
            ("P8c_missing_x", {"type": "落石", "size": 5.0, "y": 2.0}),
            ("P8d_missing_y", {"type": "落石", "size": 5.0, "x": 1.0}),
            # `type` 缺失（`CONSENSUS.md` §5.2 U1：源码推断亦关连接，本点把它实测掉）
            ("P8e_missing_type", {"size": 5.0, "x": 1.0, "y": 2.0}),
        ):
            rec = p.case(cid, "addObstacle", params)
            if rec.get("conn") == "CLOSED":
                p.notes.append(f"{cid} 关连接 ⇒ 已重连并重 start：{p.reconnect()}")

        # 顺序自检（可失败）：关连接类必须全部排在非关连接类之后
        assert_case_order(p.cases)

        doc = {
            "schema": 1,
            "side": "orig",
            "net": net,
            "port": port,
            "step": PROBE_STEP,
            "cases": p.cases,
            "notes": p.notes,
        }
        with open(out_path, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
        print(f"[done] {len(p.cases)} cases -> {out_path}")
        for note in p.notes:
            print(f"  [note] {note}")
        return EXIT_OK
    except Exception:
        traceback.print_exc()
        return EXIT_FAILED
    finally:
        stop_proc(proc)


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """CLI 参数（与既有探针同风格：`--port` / `--net` / `--out` + 起停路径）。"""
    ap = argparse.ArgumentParser(
        description="对原版 LiikeSim 实测 M5 障碍物族 2 条命令的真实响应（供黄金语料重建）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="原版端口（默认 7000，独占）")
    ap.add_argument("--net", default=DEFAULT_NET, help="路网 XML（写进 start 请求）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="采集结果落点（默认 tools/golden/m5_obstacles/）")
    ap.add_argument("--log", default=DEFAULT_LOG, help="jar 日志落点（默认 runs/，不入库）")
    ap.add_argument("--jar", default=DEFAULT_JAR, help="原版 simapp-socket.jar")
    ap.add_argument("--java", default=DEFAULT_JAVA, help="java 可执行文件")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。返回 0 采集成功 / 1 采集异常 / 3 环境不可用。"""
    args = _parse_args(argv)
    return run(args.port, args.net, args.out, args.log, args.jar, args.java)


if __name__ == "__main__":
    raise SystemExit(main())
