#!/usr/bin/env python
"""Capture per-vehicle trajectories from the ORIGINAL jar through the ``/w3d/getVehicles`` bulk endpoint.

Why not ``C:\\simfiles\\``?
--------------------------
The original's result export (``SimResultUtilsV3.analysis``) is unreachable in a
headless/HTTP-driven run: ``showStopPanel``/``showDelayPanel`` dereference the
``SimResultUtilsV3.roadNo``/``laneNo`` statics, which are only ever set by a GUI
dialog ("设置特例车道数据统计").  Without them the whole export throws NPE and
is swallowed as ``仿真结果展示失败``.  Verified 2026-11-25.

So we harvest the same state through the Web3D bulk endpoint instead:
``GET /simapp/w3d/getVehicles`` -> ``[{vehicleId, angle, x, y}, ...]`` for every
active vehicle in one call (~1.8 ms).

Output
------
``traj.csv``      sim_time,vehicle_id,x,y,angle   (one row per vehicle per sample)
``samples.csv``   sim_time,vehicle_count          (once per simulated second)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from orig_capture import SimClient, _load  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--net", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--end", type=float, default=3700.0)
    ap.add_argument("--step", type=float, default=0.1)
    ap.add_argument("--every", type=int, default=1, help="sample every N physics steps")
    ap.add_argument("--port", type=int, default=8010)
    args = ap.parse_args(argv)

    os.makedirs(args.out, exist_ok=True)
    client = SimClient(port=args.port)
    _load(client, args.net, "", args.step)

    traj_path = os.path.join(args.out, "traj.csv")
    samp_path = os.path.join(args.out, "samples.csv")
    n_steps = int(round(args.end / args.step))
    t0 = time.time()
    n_samples = 0
    with open(traj_path, "w", encoding="utf-8", buffering=1 << 20) as ft, \
            open(samp_path, "w", encoding="utf-8") as fs:
        ft.write("sim_time,vehicle_id,x,y,angle\n")
        fs.write("sim_time,vehicle_count\n")
        for k in range(1, n_steps + 1):
            client.get("/simulationStep")
            if k % args.every:
                continue
            sim_t = round(k * args.step, 4)
            raw = client.get("/w3d/getVehicles")
            rows = json.loads(raw) if raw.strip() else []
            for r in rows:
                ft.write(f"{sim_t},{r['vehicleId']},{r['x']},{r['y']},{r['angle']}\n")
            n_samples += len(rows)
            if k % 10 == 0:
                fs.write(f"{sim_t},{len(rows)}\n")
            if k % 6000 == 0:
                el = time.time() - t0
                print(f"  t={sim_t:7.1f} veh={len(rows):4d} rows={n_samples:8d} wall={el:6.1f}s", flush=True)
    el = time.time() - t0
    print(f"[done] {n_samples} rows, wall={el:.1f}s -> {traj_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
