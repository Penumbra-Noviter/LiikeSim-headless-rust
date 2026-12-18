#!/usr/bin/env python
"""_proof_harness.py —— 真 socket 验收工具的共用传输 / 进程 / CLI harness（TD-211 / T-136A）。

为什么需要这个模块（TD-211，架构审查 2026-12-19 候选 #1）
----------------------------------------------------------------------------------------
`tools/proto_smoke.py`、`tools/m2_parity_diff.py`、`tools/m3_parity_diff.py` 三个「自起
`liikesim-rs serve` → 真 socket 发命令 → 收尾杀进程复核端口」的工具，各自复制了一整套
**与协议语义无关** 的管道代码：`ProtoSocket`、仓库根 / 环境变量清理、`netstat` 端口占用
判定、起停服务、重连循环、`--port` 校验、日志尾巴读取（16 个同名 helper，相似度 0.93–1.00）。
一份改动要靠人记得同步三处，漂移只是时间问题 ⇒ 判定逻辑只此一处。

边界（T-136A 明确**不**抽什么）
-------------------------------
只收「传输 / 进程 / CLI 管道」。**不收**任何黄金期望、比对策略、`Row`、`_fmt`、`_clip`
与各工具自己的 `_parse_args` —— 那些是各工具的断言口径，形状天然不同，强行统一会把
「三套独立对拍」变成「一套共享口径」。

用法::

    from _proof_harness import (
        ProtoSocket, clean_env, connect, kill_tree, port_arg, port_in_use,
        repo_root, start_server, tail, wait_port_free, wait_port_bindable,
    )

为保持各工具既有内部命名与调用点不动，工具内统一别名导入（如 `repo_root as _repo_root`）。

口径统一说明（T-136A）
----------------------
- **占用判据**一律为「`netstat -ano` 本地地址列以 `:<port>` 结尾且**非 `TIME_WAIT`** 的行」
  （[`port_in_use`] / [`wait_port_free`]）。此前 `proto_smoke._wait_port_free` 实际未滤
  `TIME_WAIT`，与其自身文档「判据只看本地地址列的非 TIME_WAIT 行」相反；统一后按文档口径。
- `netstat` 字面命中行（[`port_report`] 第二项）只供日志留证，不参与判定。
- `ProtoSocket.call` 统一 `ensure_ascii=False`（请求里的中文原样 UTF-8 发出；服务端 JSON
  解析与转义与否无关）。分帧只认 `\n`，不假设一次 `recv` 拿到整条响应。
- `wait_port_free` 返回三元组 `(是否释放, 占用行, 字面命中行)`，三工具同一形状。

自检::

    python tools/_proof_harness.py     # 0 = 通过；1 = 语义漂移
"""

from __future__ import annotations

import argparse
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, TextIO

from _spawn import no_window

__all__ = [
    "ProtoSocket",
    "clean_env",
    "connect",
    "kill_tree",
    "port_arg",
    "port_in_use",
    "port_report",
    "repo_root",
    "start_server",
    "tail",
    "wait_port_bindable",
    "wait_port_free",
]

#: 三工具共用的默认服务端口（`proto_smoke` 的主实例端口；黄金语料可覆盖）。
DEFAULT_PORT = 7033


class ProtoSocket:
    """一请求一响应文本客户端（单行 JSON + `\\n` 分帧，按需累积到换行）。

    自带实现（不依赖其它工具的内部实现），也不假设一次 `recv` 能拿到整条响应
    （服务端保证「内容 + `\\n`」一次写出，但 TCP 仍可能分段）。
    """

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT,
                 timeout: float = 60.0, recv_size: int = 65536) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = b""
        self._recv_size = recv_size

    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令并返回响应文本（已去掉行尾换行）。"""
        msg = json.dumps({
            "clientRequestFunction": function,
            "clientRequestParameter": params or {},
        }, ensure_ascii=False) + "\n"
        self._sock.sendall(msg.encode("utf-8"))
        while b"\n" not in self._buf:
            chunk = self._sock.recv(self._recv_size)
            if not chunk:
                raise ConnectionError(f"服务端关闭连接（等待 {function} 的响应时）")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip()

    def close(self) -> None:
        """关闭连接。"""
        self._sock.close()


def repo_root() -> Path:
    """仓库根（`tools/` 的上一级）：默认 exe / 语料 / 日志都相对它解析。"""
    return Path(__file__).resolve().parents[1]


def clean_env() -> dict[str, str]:
    """剔除全部 `LS_*` 的环境变量副本（验的是默认构建行为）。"""
    return {k: v for k, v in os.environ.items() if not k.startswith("LS_")}


def port_report(port: int) -> tuple[list[str], list[str]]:
    """`netstat -ano` 里「本端口仍在本地地址列」的行，以及字面命中本端口的全部行。

    本地列 = netstat 第 2 列以 `:<port>` 结尾。已结束连接的 `TIME_WAIT` 残留会把
    `<port>` 列在**远端地址**列（本地是客户端临时端口），那不是端口被占；但 `TIME_WAIT`
    也可能出现在本地列（服务端先关连接），故 [`port_in_use`] 再滤一次 `TIME_WAIT`。
    两项都返回：前者供占用判定，后者供日志留证（便于按 `findstr <port>` 口径核对）。
    """
    try:
        out = subprocess.run(
            ["netstat", "-ano"], capture_output=True, text=True, timeout=60, **no_window(),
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


def port_in_use(port: int) -> list[str]:
    """netstat 里本端口的**非 `TIME_WAIT`** 本地行（= 真被占用：LISTENING/ESTABLISHED/…）。"""
    local_hits, _ = port_report(port)
    return [line for line in local_hits if "TIME_WAIT" not in line]


def wait_port_free(port: int, timeout: float = 10.0) -> tuple[bool, list[str], list[str]]:
    """轮询直到本端口不再被占用（返回 `(是否释放, 占用行, 字面命中行)`）。

    判据同 [`port_in_use`]（本地列且非 `TIME_WAIT`）；`netstat` 执行失败行不带
    `TIME_WAIT` ⇒ 视为占用并轮询到超时，不会静默放过。
    """
    deadline = time.time() + timeout
    while True:
        local_hits, any_hits = port_report(port)
        busy = [line for line in local_hits if "TIME_WAIT" not in line]
        if not busy:
            return True, [], any_hits
        if time.time() >= deadline:
            return False, busy, any_hits
        time.sleep(0.25)


def wait_port_bindable(port: int, timeout: float = 10.0) -> bool:
    """轮询直到端口可绑（幂等重跑时容忍上一次的残留）。

    **仅作辅助信号**：Windows 允许两个进程绑同一 `addr:port`（不做 `SO_EXCLUSIVEADDRUSE`），
    所以「能 bind」不能证明端口空闲，占用判定以 [`port_in_use`] 的 netstat 结论为准。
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


def kill_tree(pid: int) -> None:
    """按 PID 树强制结束服务进程（`taskkill /F /T /PID`）。"""
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)], capture_output=True, text=True,
                   **no_window())


def start_server(exe: Path, net: Path, port: int, dt: float, sink: TextIO,
                 result_dir: Path | None = None) -> subprocess.Popen[str]:
    """起 `liikesim-rs serve`，输出写到 `sink`（文件句柄），并剔除继承的 `LS_*`。

    `result_dir` 非空时追加 `--result-dir <dir>`，把服务端落盘根注入成与断言同一目录；
    `None` ⇒ 不传 ⇒ 服务端用默认值（默认行为不变）。
    """
    cmd = [str(exe), "serve", "--net", str(net), "--dt", str(dt), "--port", str(port)]
    if result_dir is not None:
        cmd += ["--result-dir", str(result_dir)]
    return subprocess.Popen(cmd, stdout=sink, stderr=subprocess.STDOUT, env=clean_env(),
                            **no_window())


def connect(port: int, timeout: float = 25.0, socket_timeout: float = 60.0,
            recv_size: int = 65536) -> ProtoSocket:
    """等服务起来并连上（就绪探测第一段）。

    `socket_timeout` / `recv_size` 按工具差异显式传入（`m3` 用 120 s / 1 MiB，其余用默认）。
    """
    deadline = time.time() + timeout
    last: Exception | None = None
    while time.time() < deadline:
        try:
            return ProtoSocket(port=port, timeout=socket_timeout, recv_size=recv_size)
        except OSError as exc:
            last = exc
            time.sleep(0.2)
    raise RuntimeError(f"连不上 127.0.0.1:{port}（{last}）")


def tail(path: Path, count: int = 8) -> list[str]:
    """读文件尾部若干行（服务端输出留证用；文件不存在时返回一行说明）。"""
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-count:]
    except OSError as exc:
        return [f"读取 {path} 失败: {exc}"]


def port_arg(text: str) -> int:
    """`--port` 校验：必须是 1..65535 的整数（超范围由 argparse 以退出码 2 拒绝）。"""
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"端口必须是整数：{text!r}")
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f"端口必须在 1..65535：{value}")
    return value


def _self_check() -> int:
    """自检（不起服务、不依赖 exe）：分帧、非法端口拒绝、`LS_*` 过滤、仓库根定位。"""
    problems: list[str] = []

    # 1) 单行 JSON 分帧：服务端把一条响应拆成两段发，客户端必须拼回整条；第二条仍可读。
    srv, cli = socket.socketpair()
    got_reqs: list[dict[str, Any]] = []

    def _serve() -> None:
        buf = b""
        for reply in ('{"a":1}', '{"b":"中文"}'):
            while b"\n" not in buf:
                chunk = srv.recv(4096)
                if not chunk:
                    return
                buf += chunk
            line, buf = buf.split(b"\n", 1)
            got_reqs.append(json.loads(line.decode("utf-8")))
            payload = (reply + "\n").encode("utf-8")
            srv.sendall(payload[:3])
            time.sleep(0.01)
            srv.sendall(payload[3:])

    th = threading.Thread(target=_serve, daemon=True)
    th.start()
    # 直接用裸 socket 走 ProtoSocket 的协议路径（绕过 create_connection）。
    sock = ProtoSocket.__new__(ProtoSocket)
    sock._sock = cli
    sock._sock.settimeout(5.0)
    sock._buf = b""
    sock._recv_size = 65536
    # ProtoSocket.close() 同时关掉对端（socketpair 语义），故先取响应再关。
    try:
        r1 = sock.call("cmdA", {"x": "中文"})
        r2 = sock.call("cmdB")
        if (r1, r2) != ('{"a":1}', '{"b":"中文"}'):
            problems.append(f"分帧响应不符：{r1!r}, {r2!r}")
        if got_reqs[0] != {"clientRequestFunction": "cmdA",
                           "clientRequestParameter": {"x": "中文"}}:
            problems.append(f"请求体不符：{got_reqs[0]!r}")
        if got_reqs[1].get("clientRequestParameter") != {}:
            problems.append(f"缺省参数应为空对象：{got_reqs[1]!r}")
    except Exception as exc:  # noqa: BLE001 - 自检必须把任何异常都记成问题
        problems.append(f"分帧调用异常：{exc!r}")
    finally:
        sock.close()
        srv.close()
        th.join(timeout=2)

    # 2) 端口校验：0 / 65536 / 非数字必须拒；1 与 65535 必须收。
    for bad in ("0", "65536", "abc"):
        try:
            port_arg(bad)
            problems.append(f"port_arg({bad!r}) 未拒绝")
        except argparse.ArgumentTypeError:
            pass
    if (port_arg("1"), port_arg("65535")) != (1, 65535):
        problems.append("port_arg 边界值未通过")

    # 3) clean_env：剔除 LS_*，保留其它键。
    os.environ["LS_SELF_CHECK_TMP"] = "1"
    try:
        if any(k.startswith("LS_") for k in clean_env()):
            problems.append("clean_env 未剔除 LS_*")
        if "PATH" not in clean_env() and "Path" not in clean_env():
            problems.append("clean_env 误删了非 LS_ 变量")
    finally:
        os.environ.pop("LS_SELF_CHECK_TMP", None)

    # 4) repo_root：tools/ 的上一级，须含 tools/ 与 Cargo.toml。
    root = repo_root()
    if not (root / "tools").is_dir() or not (root / "Cargo.toml").is_file():
        problems.append(f"repo_root 定位不对：{root}")

    # 5) tail：文件不存在返回一行说明，存在返回尾 N 行。
    missing = tail(root / "no_such_file_for_self_check.log")
    if len(missing) != 1 or "失败" not in missing[0]:
        problems.append(f"tail 缺文件回退不符：{missing!r}")

    if problems:
        for p in problems:
            print(f"[FAIL] {p}", file=sys.stderr)
        return 1
    print("[OK] _proof_harness 自检通过（分帧 / 端口校验 / 环境清理 / 仓库根 / tail）")
    return 0


if __name__ == "__main__":
    sys.exit(_self_check())