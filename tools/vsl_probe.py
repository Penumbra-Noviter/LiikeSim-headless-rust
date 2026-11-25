#!/usr/bin/env python
"""VSL 语义对照探针：同一套步骤分别打原版 jar 与 liikesim-rs，比较限速的实际效果。

提问：`setRsuSpeedLimit(rsuId, 40)`（40 km/h = 11.1 m/s）之后，
      路口合流区里的车真的会降到 ≤ 11.1 m/s 吗？跟驰中的车受不受限？区外车受影响吗？

做法（两个仿真器都走 7000 文本协议，命令集相同）：
  A 段：不设限速，跑 t=0→T1，每秒采样每车 (x, y, speed, edge, lane)
  B 段：setRsuSpeedLimit(RSU_1, 40)，跑 T1→T2，同样采样
输出：分「VSL 区内 / 区外」「自由流 / 跟驰」四个组合的速度分布，以及
      区内车速超过限速的车辆占比（这是判断「限速是否真的作用于跟驰车」的关键指标）。

用法：
  python tools/vsl_probe.py --port 7000 --net <路网.xml> --limit 40 --t1 240 --t2 480
"""

from __future__ import annotations

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from orig_socket_traj import SocketSim  # noqa: E402

# VSL 控制区（原版 liikeSim backend）= 加速车道所在路段整幅 + 上游 100 m
ZONE_EDGE = 3
UPSTREAM_EDGE = 2
UPSTREAM_TAIL = 100.0


def in_zone(edge: int, pos: float) -> bool:
    """按边缘/位置判定是否在 VSL 控制区内。"""
    if edge == ZONE_EDGE:
        return True
    if edge == UPSTREAM_EDGE and pos is not None and pos >= 112.54 - UPSTREAM_TAIL:
        return True
    return False


def run(port: int, net: str, limit_kmh: float, t1: float, t2: float, step: float) -> dict:
    """跑 A/B 两段并汇总速度统计。"""
    sim = SocketSim(port=port)
    sim.call("start", {
        "roadNetworkXmlFilePath": os.path.abspath(net),
        "signalTimingXmlFilePath": "",
        "timeStep": step,
    })
    limit_ms = limit_kmh / 3.6
    out: dict[str, dict[str, list]] = {"A": {"in": [], "out": [], "over": []},
                                       "B": {"in": [], "out": [], "over": []}}
    steps = int(round(t2 / step))
    switch = int(round(t1 / step))
    for k in range(1, steps + 1):
        if k == switch + 1:
            reply = sim.call("setRsuSpeedLimit", {"rsuId": "RSU_1", "speedLimitKmh": limit_kmh})
            print(f"  [t={t1:.0f}] setRsuSpeedLimit({limit_kmh}) -> {reply!r}")
        sim.call("simulationStep")
        if k % 10:
            continue
        phase = "A" if k <= switch else "B"
        vehicles = sim.call_json("getAllVehiclesInfo", {
            "attributes": ["speed", "edgeId", "position", "isTransfer"],
        })
        if not isinstance(vehicles, dict):
            continue
        for _vid, v in vehicles.items():
            sp = v.get("speed")
            if sp is None or v.get("isTransfer"):
                continue
            zone = in_zone(v.get("edgeId"), v.get("position"))
            out[phase]["in" if zone else "out"].append(sp)
            if zone and sp > limit_ms + 0.5:
                out[phase]["over"].append(sp)
    sim.close()

    def summarize(phase: str) -> dict:
        d = out[phase]
        inside = sorted(d["in"])
        outside = sorted(d["out"])
        n_in = len(inside)
        return {
            "phase": phase,
            "n_in_zone": n_in,
            "n_out_zone": len(outside),
            "in_zone_mean": round(sum(inside) / n_in, 3) if n_in else None,
            "in_zone_p90": round(inside[int(n_in * 0.9)], 3) if n_in else None,
            "in_zone_max": round(inside[-1], 3) if n_in else None,
            "in_zone_over_limit_ratio": round(len(d["over"]) / n_in, 3) if n_in else None,
            "out_zone_mean": round(sum(outside) / len(outside), 3) if outside else None,
        }

    return {"A_before": summarize("A"), "B_after": summarize("B"), "limit_ms": round(limit_ms, 3)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=7000)
    ap.add_argument("--net", required=True)
    ap.add_argument("--limit", type=float, default=40.0)
    ap.add_argument("--t1", type=float, default=240.0)
    ap.add_argument("--t2", type=float, default=480.0)
    ap.add_argument("--step", type=float, default=0.1)
    ap.add_argument("--json", default="")
    args = ap.parse_args(argv)

    res = run(args.port, args.net, args.limit, args.t1, args.t2, args.step)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(res, fh, ensure_ascii=False, indent=2)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
