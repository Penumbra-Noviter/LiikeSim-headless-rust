#!/usr/bin/env python
"""Drive the ORIGINAL LiikeSim jar (HTTP 8010) to completion and harvest its outputs.

Why this exists
---------------
The only ground truth for traffic-flow fidelity is a full original run that dumps
``simTrajectory.csv``.  That requires a road network containing ``<trunkLine>``
(otherwise ``endTime == 0`` and nothing is ever written).

Behaviour
---------
1. ``GET /simapp/open/start``               -- load road net + timing
2. loop ``GET /simapp/simulationStep``      -- 10 steps == 1 simulated second
3. sample ``getSimulationTime`` / ``getVehicleCount`` once per simulated second
4. when the run finishes, copy ``C:\\simfiles\\*`` into ``--out``
5. write ``samples.csv`` (t, vehicle_count) next to the copied files

The original jar must already be running (HTTP mode, port 8010).

Usage
-----
    python tools/orig_capture.py --net <roadnet.xml> --out runs/orig_highM
"""

from __future__ import annotations

import argparse
import http.client
import os
import shutil
import sys
import time
import urllib.parse

__all__ = ["SimClient", "main"]

SIMFILES = r"C:\simfiles"


class SimClient:
    """Minimal keep-alive HTTP client for the original jar's ``/simapp`` API."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8010, timeout: float = 30.0) -> None:
        self._host = host
        self._port = port
        self._timeout = timeout
        self._conn = http.client.HTTPConnection(host, port, timeout=timeout)

    def get(self, path: str, params: dict[str, str] | None = None) -> str:
        """GET ``/simapp<path>`` and return the decoded body (UTF-8, lossy)."""
        url = "/simapp" + path
        if params:
            url += "?" + urllib.parse.urlencode(params, encoding="utf-8")
        for attempt in range(3):
            try:
                self._conn.request("GET", url)
                resp = self._conn.getresponse()
                body = resp.read().decode("utf-8", "replace")
                if resp.status != 200:
                    raise RuntimeError(f"HTTP {resp.status} for {url}: {body[:200]}")
                return body
            except (http.client.HTTPException, OSError):
                if attempt == 2:
                    raise
                self._conn.close()
                self._conn = http.client.HTTPConnection(self._host, self._port, timeout=self._timeout)
                time.sleep(0.5)
        raise AssertionError("unreachable")

    def as_float(self, path: str, params: dict[str, str] | None = None) -> float:
        return float(self.get(path, params))


def _load(client: SimClient, net: str, timing: str, step: float) -> None:
    # `timingFilePath` is a *required* request parameter -- it must be present even
    # when empty (the road net carries its own <signalTimings>).
    params = {
        "xmlFilePath": os.path.abspath(net),
        "timingFilePath": os.path.abspath(timing) if timing else "",
        "timeStep": repr(step),
    }
    body = client.get("/open/start", params)
    print(f"[load] open/start -> {body!r}")
    tl = client.get("/valueRetrieval/getTrafficLightIdList")
    print(f"[load] trafficLightIdList={tl}")


def _drain_step(client: SimClient, target_t: float, sample_every_s: float, samples: list) -> float:
    """Step until ``getSimulationTime() >= target_t``; return the reached time."""
    step_counter = 0
    last_sample_s = -1.0
    t = client.as_float("/valueRetrieval/getSimulationTime")
    started = time.time()
    while t < target_t:
        client.get("/simulationStep")
        step_counter += 1
        if step_counter % 10 == 0:
            t = client.as_float("/valueRetrieval/getSimulationTime")
            whole = int(t)
            if whole != last_sample_s and whole % max(1, int(sample_every_s)) == 0:
                last_sample_s = whole
                n = int(float(client.get("/valueRetrieval/getVehicleCount")))
                samples.append((t, n))
                if whole % 300 == 0:
                    el = time.time() - started
                    print(f"  t={t:8.1f}  veh={n:4d}  wall={el:6.1f}s  ({t/max(el,1e-9):.1f} sim-s/wall-s)")
    return t


def _harvest(out_dir: str) -> list[str]:
    """Copy everything under ``C:\\simfiles`` into ``out_dir``."""
    os.makedirs(out_dir, exist_ok=True)
    copied: list[str] = []
    if not os.path.isdir(SIMFILES):
        print(f"[harvest] {SIMFILES} missing")
        return copied
    for name in sorted(os.listdir(SIMFILES)):
        src = os.path.join(SIMFILES, name)
        if not os.path.isfile(src):
            continue
        dst = os.path.join(out_dir, name)
        shutil.copy2(src, dst)
        copied.append(dst)
        print(f"[harvest] {name}  {os.path.getsize(src)} bytes")
    return copied


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--net", required=True, help="road network xml")
    ap.add_argument("--timing", default="", help="timing xml (optional)")
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--step", type=float, default=0.1)
    ap.add_argument("--end", type=float, default=3700.0, help="advance until this sim time")
    ap.add_argument("--port", type=int, default=8010)
    args = ap.parse_args(argv)

    client = SimClient(port=args.port)
    _load(client, args.net, args.timing, args.step)

    samples: list[tuple[float, int]] = []
    t_end = _drain_step(client, args.end, 1.0, samples)
    print(f"[step] reached t={t_end}")

    copied = _harvest(args.out)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "samples.csv"), "w", encoding="utf-8") as fh:
        fh.write("sim_time,vehicle_count\n")
        for t, n in samples:
            fh.write(f"{t:.4f},{n}\n")
    print(f"[done] {len(copied)} files copied to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
