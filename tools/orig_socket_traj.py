#!/usr/bin/env python
"""Capture per-vehicle trajectories from the ORIGINAL jar over the socket protocol (port 7000).

为什么用 socket 版而不是 HTTP 版
--------------------------------
`simapp-1.0.2.jar` 是**未打补丁的教育版**：教育版车型不能挂 OBU（`F:\\rs\\docs\\07 §1.2`），
RSU 收不到 BSM；训练基准 run 用的是打过补丁的 `simapp-socket.jar`（BUSSINESS_EDITION，OBU 生效）。
两者仿真内核逐条目 SHA-256 完全相同（仅 `AppLauncher`/`SimappApplication`/`SimCheckUtils`
三个授权类 + MANIFEST/pom 不同），所以**交通流动力学不受影响**，但为了证据链干净、
并拿到 `getAllVehiclesInfo` 的真实 `edgeId/laneId/speed/position`（而不是按几何反推），
这里统一改用 socket 版采集。

输出 `traj.csv`：`sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y`

用法：
    python tools/orig_socket_traj.py --net <路网.xml> --out runs/orig_sock_highM --end 3700
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time

__all__ = ["SocketSim", "main"]

MAX_BYTE = 8 * 1024 * 1024

CAPTURE_ATTRS = ["edgeId", "laneId", "speed", "position", "isTransfer", "xCoordinate", "yCoordinate"]


class SocketSim:
    """LiikeSim 7000 文本协议客户端（单行 JSON + \\n 分帧）。"""

    def __init__(self, host: str = "127.0.0.1", port: int = 7000, timeout: float = 120.0) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = b""

    def call(self, function: str, params: dict | None = None) -> str:
        msg = json.dumps({
            "clientRequestFunction": function,
            "clientRequestParameter": params or {},
        }) + "\n"
        self._sock.sendall(msg.encode("utf-8"))
        while b"\n" not in self._buf:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise ConnectionError("socket 关闭")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip()

    def call_json(self, function: str, params: dict | None = None):
        text = self.call(function, params)
        try:
            return json.loads(text)
        except json.JSONDecodeError:
            raise RuntimeError(f"{function} 返回非 JSON：{text[:200]}")

    def close(self) -> None:
        self._sock.close()


def _write_header(path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--net", required=True)
    ap.add_argument("--out", required=True, help="输出目录")
    ap.add_argument("--end", type=float, default=3700.0)
    ap.add_argument("--step", type=float, default=0.1)
    ap.add_argument("--every", type=int, default=1, help="每 N 个仿真步采样一次")
    ap.add_argument("--port", type=int, default=7000)
    args = ap.parse_args(argv)

    out_dir = args.out
    os.makedirs(out_dir, exist_ok=True)
    traj_path = os.path.join(out_dir, "traj.csv")
    samples_path = os.path.join(out_dir, "samples.csv")

    sim = SocketSim(port=args.port)
    print(f"[load] start -> {sim.call('start', {'roadNetworkXmlFilePath': os.path.abspath(args.net), 'signalTimingXmlFilePath': '', 'timeStep': args.step})!r}")
    print(f"[load] t={sim.call('getSimulationTime')}")

    n_steps = int(round(args.end / args.step))
    t0 = time.time()
    rows = 0
    with open(traj_path, "w", encoding="utf-8", buffering=1 << 20) as ft, \
            open(samples_path, "w", encoding="utf-8") as fs:
        ft.write("sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y\n")
        fs.write("sim_time,vehicle_count\n")
        for k in range(1, n_steps + 1):
            sim.call("simulationStep")
            if k % args.every:
                continue
            sim_t = float(sim.call("getSimulationTime"))
            vehicles = sim.call_json("getAllVehiclesInfo", {"attributes": CAPTURE_ATTRS})
            if not isinstance(vehicles, dict):
                continue
            for vid, v in vehicles.items():
                ft.write(
                    f"{sim_t},{vid},{v.get('edgeId')},{v.get('laneId')},{v.get('speed')},"
                    f"{v.get('position')},{1 if v.get('isTransfer') else 0},"
                    f"{v.get('xCoordinate')},{v.get('yCoordinate')}\n"
                )
                rows += 1
            fs.write(f"{sim_t},{len(vehicles)}\n")
            if k % 6000 == 0:
                el = time.time() - t0
                print(f"  t={sim_t:7.1f} veh={len(vehicles):4d} rows={rows:8d} wall={el:6.1f}s", flush=True)
    print(f"[done] {rows} rows, wall={time.time() - t0:.1f}s -> {traj_path}")
    sim.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
