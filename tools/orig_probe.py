#!/usr/bin/env python
"""按**扩展属性**采集原版轨迹，用于查「连接器入口 1 s 驻留」的机理。

与 `orig_socket_traj.py` 的区别：多要了 `lastSpeed / acceleration / nextEdgeId /
routeEdgeId / targetLaneIdList`。这些字段是原版 `getAllVehiclesInfo` 官方协议里就有的
（`VehicleValueRetrieval.getSingleVehicleInfo` 的 switch 分支），所以**不需要改 jar**。

动机：原版停车时长恒为 1.00 s、位置固定在连接器入口 3–6 m，但三份反编译按公式反推的
`gap2pred`（≈14–15 m）不可能触发刹车。要判定到底是
① `nextEdgeId == null`（换路分支变了）、
② `isTransfer` 翻转、
③ 或 `acceleration/lastSpeed` 揭示的硬置 0，
就需要这几个字段在同一时刻的取值。

输出 `probe.csv`：`sim_time,vehicle_id,edge,lane,is_transfer,speed,last_speed,accel,position,next_edge,route_edge,x,y`

用法：
    python tools/orig_probe.py --net <路网.xml> --out runs/orig_probe --end 900
"""

from __future__ import annotations

import argparse
import os
import sys

from orig_socket_traj import SocketSim

PROBE_ATTRS = [
    "edgeId", "laneId", "isTransfer", "speed", "lastSpeed", "acceleration",
    "position", "nextEdgeId", "routeEdgeId", "xCoordinate", "yCoordinate",
]

HEADER = ("sim_time,vehicle_id,edge,lane,is_transfer,speed,last_speed,accel,"
          "position,next_edge,route_edge,x,y")


def _cell(value) -> str:
    """JSON 值 -> CSV 单元格（None / 列表都要能落盘）。"""
    if value is None:
        return ""
    if isinstance(value, (list, tuple)):
        return "|".join(str(x) for x in value)
    return str(value)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--net", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--end", type=float, default=900.0)
    ap.add_argument("--step", type=float, default=0.1)
    ap.add_argument("--port", type=int, default=7000)
    args = ap.parse_args(argv)

    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "probe.csv")

    sim = SocketSim(port=args.port)
    print(f"[load] start -> {sim.call('start', {'roadNetworkXmlFilePath': os.path.abspath(args.net), 'signalTimingXmlFilePath': '', 'timeStep': args.step})!r}")
    print(f"[load] t={sim.call('getSimulationTime')}")

    n_steps = int(round(args.end / args.step))
    rows = 0
    with open(path, "w", encoding="utf-8", buffering=1 << 20) as fh:
        fh.write(HEADER + "\n")
        for k in range(1, n_steps + 1):
            sim.call("simulationStep")
            sim_t = float(sim.call("getSimulationTime"))
            vehicles = sim.call_json("getAllVehiclesInfo", {"attributes": PROBE_ATTRS})
            if not isinstance(vehicles, dict):
                continue
            for vid, v in vehicles.items():
                fh.write(
                    f"{sim_t},{vid},{_cell(v.get('edgeId'))},{_cell(v.get('laneId'))},"
                    f"{1 if v.get('isTransfer') else 0},{_cell(v.get('speed'))},"
                    f"{_cell(v.get('lastSpeed'))},{_cell(v.get('acceleration'))},"
                    f"{_cell(v.get('position'))},{_cell(v.get('nextEdgeId'))},"
                    f"{_cell(v.get('routeEdgeId'))},{_cell(v.get('xCoordinate'))},"
                    f"{_cell(v.get('yCoordinate'))}\n"
                )
                rows += 1
            if k % 2000 == 0:
                print(f"  t={sim_t:7.1f} veh={len(vehicles):4d} rows={rows:8d}", flush=True)
    print(f"[done] {rows} rows -> {path}")
    sim.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
