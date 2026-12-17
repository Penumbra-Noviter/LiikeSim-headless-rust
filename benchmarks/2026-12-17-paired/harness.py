#!/usr/bin/env python
"""Controlled alternating benchmark: original Java jar vs liikesim-rs.

Design:
- Same machine, same road network, same training program (main.py, unmodified),
  same baseline command, same port, fresh server process per run.
- Runs alternate orig_1, rust_1, orig_2, rust_2, ... to spread machine-load drift.
- Original JVM runs with Java 8 GC logging flags; GC pauses are parsed after each run.
- Every run writes a self-contained directory under runs/paired_bench_20261217/<tag>/.
- No repository source files are modified by this script.

This script does NOT start gate.py; run gate separately (it is CPU-heavy and would
contaminate wall-clock measurements).
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import hashlib
import json
import os
import platform
import re
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(r"D:\Desktop\ai-course\liikesim-rs")
ART_ROOT = ROOT / "runs" / "paired_bench_20261217"
NET = Path(r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml")
TRAIN_DIR = Path(r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序")
PY = Path(r"D:\Desktop\ai-course\venv38\Scripts\python.exe")
SIM_DIR = Path(r"D:\Desktop\ai-course")
JAVA = Path(r"D:\Desktop\ai-course\jre\bin\java.exe")
JAR = Path(r"D:\Desktop\ai-course\simapp-socket.jar")
EXE = ROOT / "target" / "release" / "liikesim-rs.exe"
MAX_BYTES = 1024 * 1024

CREATE_NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(MAX_BYTES)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def clean_env() -> dict[str, str]:
    drop_prefixes = ("LS_", "JAVA_TOOL_OPTIONS", "_JAVA_OPTIONS", "JDK_JAVA_OPTIONS")
    return {k: v for k, v in os.environ.items() if not k.upper().startswith(drop_prefixes)}


def git_head() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    except Exception as exc:  # pragma: no cover - diagnostic only
        return f"unavailable: {exc}"


def git_status() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "status", "--porcelain"], text=True).strip()
    except Exception as exc:  # pragma: no cover
        return f"unavailable: {exc}"


def _netstat_listening_pid(port: int) -> list[int]:
    out = subprocess.run(
        ["netstat", "-ano", "-p", "TCP"],
        capture_output=True,
        text=True,
        errors="replace",
        creationflags=CREATE_NO_WINDOW,
    ).stdout
    pids: list[int] = []
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 5 and parts[0] == "TCP" and parts[3] == "LISTENING":
            local = parts[1]
            if local.rsplit(":", 1)[-1] == str(port):
                try:
                    pids.append(int(parts[4]))
                except ValueError:
                    pass
    return pids


def port_is_listening(port: int) -> bool:
    return bool(_netstat_listening_pid(port))


def wait_port(port: int, proc: subprocess.Popen[bytes], timeout_s: float) -> float:
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout_s:
        if proc.poll() is not None:
            raise RuntimeError(f"server exited before port {port} became ready (exit={proc.returncode})")
        if port_is_listening(port):
            return time.perf_counter() - t0
        time.sleep(0.25)
    raise RuntimeError(f"server port {port} not listening after {timeout_s}s")


def wait_port_free(port: int, timeout_s: float = 30.0) -> bool:
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout_s:
        if not port_is_listening(port):
            return True
        time.sleep(0.25)
    return not port_is_listening(port)


def stop_process(proc: subprocess.Popen[bytes]) -> None:
    if proc.poll() is not None:
        return
    try:
        proc.terminate()
    except Exception:
        pass
    try:
        proc.wait(timeout=5)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
        try:
            proc.wait(timeout=5)
        except Exception:
            pass


class FILETIME(ctypes.Structure):
    _fields_ = [("dwLowDateTime", ctypes.c_uint32), ("dwHighDateTime", ctypes.c_uint32)]


def _ft_to_int(v: FILETIME) -> int:
    return (v.dwHighDateTime << 32) | v.dwLowDateTime


def _system_times() -> tuple[int, int, int]:
    idle, kernel, user = FILETIME(), FILETIME(), FILETIME()
    ok = ctypes.windll.kernel32.GetSystemTimes(
        ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user)
    )
    if not ok:
        raise OSError("GetSystemTimes failed")
    return _ft_to_int(idle), _ft_to_int(kernel), _ft_to_int(user)


class CpuMonitor(threading.Thread):
    """Sample overall system CPU utilisation every interval seconds."""

    def __init__(self, out_csv: Path, interval: float = 5.0) -> None:
        super().__init__(daemon=True)
        self.out_csv = out_csv
        self.interval = interval
        self._stop_event = threading.Event()
        self.samples: list[tuple[float, float]] = []
        self.t0 = time.perf_counter()

    def run(self) -> None:
        try:
            prev = _system_times()
        except Exception:
            prev = None
        with self.out_csv.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["t_s", "cpu_pct"])
            while not self._stop_event.wait(self.interval):
                try:
                    cur = _system_times()
                except Exception:
                    prev = None
                    continue
                if prev is not None:
                    d_idle = cur[0] - prev[0]
                    d_kernel = cur[1] - prev[1]
                    d_user = cur[2] - prev[2]
                    total = d_kernel + d_user
                    if total > 0:
                        pct = max(0.0, min(100.0, 100.0 * (1.0 - d_idle / total)))
                        t = time.perf_counter() - self.t0
                        self.samples.append((t, pct))
                        writer.writerow([f"{t:.1f}", f"{pct:.2f}"])
                        f.flush()
                prev = cur

    def stop(self) -> None:
        self._stop_event.set()
        self.join(timeout=5)

    def summary(self) -> dict[str, object]:
        vals = [p for _, p in self.samples]
        if not vals:
            return {"samples": 0}
        vals_sorted = sorted(vals)
        p95 = vals_sorted[min(len(vals_sorted) - 1, int(round(0.95 * (len(vals_sorted) - 1))))]
        return {
            "samples": len(vals),
            "mean_pct": round(statistics.mean(vals), 2),
            "median_pct": round(statistics.median(vals), 2),
            "min_pct": round(min(vals), 2),
            "max_pct": round(max(vals), 2),
            "p95_pct": round(p95, 2),
        }


GC_EVENT_RE = re.compile(r"([0-9]+(?:\.[0-9]+)?)\s*secs\]")
STOPPED_RE = re.compile(
    r"Total time for which application threads were stopped:\s*([0-9]+(?:\.[0-9]+)?)\s*seconds"
)


def parse_gc_log(path: Path) -> dict[str, object]:
    if not path.is_file():
        return {"present": False}
    text = path.read_text(encoding="utf-8", errors="replace")
    events: list[dict[str, object]] = []
    for line in text.splitlines():
        if "secs]" not in line:
            continue
        is_full = "[Full GC" in line
        is_gc = is_full or "[GC" in line
        if not is_gc:
            continue
        m = GC_EVENT_RE.search(line)
        if not m:
            continue
        events.append({"seconds": float(m.group(1)), "full": is_full})
    pauses = [float(e["seconds"]) for e in events]
    total = sum(pauses)
    role = "unknown"
    for needle, name in (("PSYoungGen", "Parallel Scavenge (PSYoungGen)"), ("G1", "G1"), ("ParNew", "ParNew"), ("CMS", "CMS")):
        if needle in text:
            role = name
            break
    summary: dict[str, object] = {
        "present": True,
        "log_bytes": path.stat().st_size,
        "collector_hint": role,
        "event_count": len(events),
        "young_count": sum(1 for e in events if not e["full"]),
        "full_count": sum(1 for e in events if e["full"]),
        "pause_total_s": round(total, 6),
        "pause_mean_ms": round(1000.0 * total / len(pauses), 3) if pauses else None,
        "pause_max_ms": round(1000.0 * max(pauses), 3) if pauses else None,
        "pause_p95_ms": None,
    }
    if pauses:
        ordered = sorted(pauses)
        summary["pause_p95_ms"] = round(1000.0 * ordered[int(round(0.95 * (len(ordered) - 1)))], 3)
    return summary


def parse_stopped_lines(*paths: Path) -> dict[str, object]:
    vals: list[float] = []
    for path in paths:
        if not path.is_file():
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        vals.extend(float(m.group(1)) for m in STOPPED_RE.finditer(text))
    return {
        "line_count": len(vals),
        "total_s": round(sum(vals), 6) if vals else 0.0,
        "max_ms": round(1000.0 * max(vals), 3) if vals else None,
    }


def read_episodes(csv_path: Path) -> list[dict[str, str]]:
    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def write_json(path: Path, obj: object) -> None:
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def collect_manifest(args: argparse.Namespace, tag_dir: Path) -> dict[str, object]:
    java_version = ""
    try:
        r = subprocess.run([str(JAVA), "-version"], capture_output=True, text=True, errors="replace",
                           creationflags=CREATE_NO_WINDOW)
        java_version = (r.stderr or r.stdout).strip()
    except Exception as exc:  # pragma: no cover
        java_version = f"unavailable: {exc}"
    manifest: dict[str, object] = {
        "created_at": now_iso(),
        "repo": str(ROOT),
        "git_head": git_head(),
        "git_status_porcelain": git_status(),
        "host": {
            "platform": platform.platform(),
            "python": sys.version,
            "cpu_count": os.cpu_count(),
            "processor": os.environ.get("PROCESSOR_IDENTIFIER", ""),
        },
        "paths": {
            "net": str(NET),
            "train_dir": str(TRAIN_DIR),
            "main_py": str(TRAIN_DIR / "main.py"),
            "sim_dir": str(SIM_DIR),
            "python": str(PY),
            "java": str(JAVA),
            "jar": str(JAR),
            "exe": str(EXE),
        },
        "hashes": {
            "net_sha256": sha256_file(NET),
            "main_py_sha256": sha256_file(TRAIN_DIR / "main.py"),
            "jar_sha256": sha256_file(JAR),
            "jar_bytes": JAR.stat().st_size,
            "exe_sha256": sha256_file(EXE),
            "exe_bytes": EXE.stat().st_size,
            "exe_mtime": datetime.fromtimestamp(EXE.stat().st_mtime).astimezone().isoformat(timespec="seconds"),
        },
        "java_version": java_version,
        "jvm_flags": [
            "-Dfile.encoding=UTF-8",
            "-Djava.awt.headless=false",
            "-XX:+PrintGCDetails",
            "-XX:+PrintGCDateStamps",
            "-XX:+PrintGCTimeStamps",
            "-XX:+PrintGCApplicationStoppedTime",
            "-Xloggc:<run_dir>/gc.log",
        ],
        "python_args": {
            "mode": "baseline",
            "max_sim_time": args.max_sim_time,
            "preheat": 180,
            "ctr_period": 30,
            "max_episode": 1,
            "seed": 42,
        },
        "port": args.port,
        "tag": tag_dir.name,
        "pairs": args.pairs,
        "schedule": args.schedule,
        "note": "fresh server process per run; alternating orig/rust; main.py unmodified",
    }
    return manifest


def run_case(engine: str, label: str, order: int, args: argparse.Namespace, tag_dir: Path,
             manifest: dict[str, object]) -> dict[str, object]:
    run_dir = tag_dir / label
    if run_dir.exists():
        raise FileExistsError(f"run directory already exists: {run_dir}")
    run_dir.mkdir(parents=True)
    main_out = run_dir / "main_out"
    main_out.mkdir()
    server_out_path = run_dir / "server.out.log"
    server_err_path = run_dir / "server.err.log"
    main_out_log = run_dir / "main.out.log"
    main_err_log = run_dir / "main.err.log"
    gc_log = run_dir / "gc.log"
    monitor_csv = run_dir / "cpu_samples.csv"

    if port_is_listening(args.port):
        raise RuntimeError(f"port {args.port} already listening before {label}: pids={_netstat_listening_pid(args.port)}")
    env = clean_env()
    if engine == "orig":
        server_cmd = [
            str(JAVA),
            "-Dfile.encoding=UTF-8",
            "-Djava.awt.headless=false",
            "-XX:+PrintGCDetails",
            "-XX:+PrintGCDateStamps",
            "-XX:+PrintGCTimeStamps",
            "-XX:+PrintGCApplicationStoppedTime",
            f"-Xloggc:{gc_log}",
            "-jar",
            str(JAR),
        ]
    elif engine == "rust":
        server_cmd = [str(EXE), "serve", "--net", str(NET), "--dt", "0.1", "--port", str(args.port)]
    else:
        raise ValueError(f"unknown engine: {engine}")

    main_cmd = [
        str(PY),
        "-u",
        "main.py",
        "--mode",
        "baseline",
        "--net",
        str(NET),
        "--simulator_dir",
        str(SIM_DIR),
        "--socket_port",
        str(args.port),
        "--max_sim_time",
        f"{args.max_sim_time:g}",
        "--preheat",
        "180",
        "--ctr_period",
        "30",
        "--max_episode",
        "1",
        "--seed",
        "42",
        "--output",
        str(main_out),
    ]

    monitor = CpuMonitor(monitor_csv, interval=5.0)
    monitor.start()

    started_at = now_iso()
    server_proc: subprocess.Popen[bytes] | None = None
    main_proc: subprocess.Popen[bytes] | None = None
    server_out_f = server_out_path.open("wb")
    server_err_f = server_err_path.open("wb")
    main_out_f = None
    main_err_f = None
    main_timeout = args.cap_seconds
    meta: dict[str, object] = {
        "label": label,
        "engine": engine,
        "order": order,
        "started_at": started_at,
        "ended_at": None,
        "run_dir": str(run_dir),
        "server_cmd": server_cmd,
        "main_cmd": main_cmd,
        "server_ready_seconds": None,
        "server_start_iso": None,
        "main_exit_code": None,
        "main_timed_out": False,
        "main_wall_seconds_external": None,
        "episode_wall_seconds": None,
        "episode_row": None,
        "status": None,
        "gc": None,
        "stopped_time": None,
        "cpu": None,
        "main_output_subdir": None,
        "error": None,
        "port_free_after": None,
    }
    try:
        meta["server_start_iso"] = now_iso()
        server_proc = subprocess.Popen(
            server_cmd,
            cwd=str(run_dir),
            env=env,
            stdout=server_out_f,
            stderr=server_err_f,
            creationflags=CREATE_NO_WINDOW,
        )
        meta["server_pid"] = server_proc.pid
        ready = wait_port(args.port, server_proc, args.server_timeout)
        meta["server_ready_seconds"] = round(ready, 3)

        meta["main_start_iso"] = now_iso()
        main_out_f = main_out_log.open("wb")
        main_err_f = main_err_log.open("wb")
        t0 = time.perf_counter()
        main_proc = subprocess.Popen(
            main_cmd,
            cwd=str(TRAIN_DIR),
            env=env,
            stdout=main_out_f,
            stderr=main_err_f,
            creationflags=CREATE_NO_WINDOW,
        )
        meta["main_pid"] = main_proc.pid
        while main_proc.poll() is None:
            if time.perf_counter() - t0 > main_timeout:
                meta["main_timed_out"] = True
                stop_process(main_proc)
                break
            time.sleep(1.0)
        external_wall = time.perf_counter() - t0
        meta["main_exit_code"] = main_proc.returncode
        meta["main_wall_seconds_external"] = round(external_wall, 3)
        meta["main_ended_iso"] = now_iso()
    except Exception as exc:
        meta["error"] = repr(exc)
        if main_proc is not None:
            stop_process(main_proc)
        raise
    finally:
        if main_proc is not None and main_proc.poll() is None:
            stop_process(main_proc)
        if main_proc is not None:
            meta["main_exit_code"] = main_proc.returncode
        if main_out_f is not None:
            main_out_f.close()
        if main_err_f is not None:
            main_err_f.close()
        if server_proc is not None:
            stop_process(server_proc)
            meta["server_pid"] = server_proc.pid
            meta["server_exit_code"] = server_proc.returncode
        server_out_f.close()
        server_err_f.close()
        time.sleep(0.5)
        meta["port_free_after"] = wait_port_free(args.port, timeout_s=30.0)
        meta["ended_at"] = now_iso()
        monitor.stop()
        meta["cpu"] = monitor.summary()
        if engine == "orig":
            meta["gc"] = parse_gc_log(gc_log)
            meta["stopped_time"] = parse_stopped_lines(server_out_path, server_err_path, gc_log)
        else:
            meta["gc"] = None
            meta["stopped_time"] = None

        subdirs = [p for p in main_out.iterdir() if p.is_dir()]
        if subdirs:
            out_dir = sorted(subdirs, key=lambda p: p.stat().st_mtime, reverse=True)[0]
            meta["main_output_subdir"] = str(out_dir)
            ep_path = out_dir / "episodes.csv"
            if ep_path.is_file():
                rows = read_episodes(ep_path)
                if rows:
                    meta["episode_row"] = rows[0]
                    try:
                        meta["episode_wall_seconds"] = float(rows[0].get("wall_seconds", ""))
                    except ValueError:
                        pass
            status_path = out_dir / "status.json"
            if status_path.is_file():
                try:
                    meta["status"] = json.loads(status_path.read_text(encoding="utf-8"))
                except Exception as exc:
                    meta["status"] = {"_parse_error": repr(exc)}
        write_json(run_dir / "meta.json", meta)
        runs_path = tag_dir / "runs.json"
        prior: list[dict[str, object]] = []
        if runs_path.is_file():
            try:
                prior = json.loads(runs_path.read_text(encoding="utf-8"))
            except Exception:
                prior = []
        prior = [m for m in prior if m.get("label") != label]
        prior.append(meta)
        prior.sort(key=lambda m: m.get("order", 9999))
        write_json(runs_path, prior)

    if meta.get("error") or meta["main_exit_code"] != 0 or meta["main_timed_out"]:
        raise RuntimeError(
            f"{label} failed: error={meta.get('error')} exit={meta['main_exit_code']} "
            f"timed_out={meta['main_timed_out']} logs={main_out_log} / {main_err_log}"
        )
    return meta


def build_schedule(pairs: int, schedule_arg: str | None) -> list[tuple[str, str]]:
    if schedule_arg:
        out = []
        for item in schedule_arg.split(","):
            item = item.strip()
            if not item:
                continue
            engine, _, idx = item.partition("_")
            if engine not in ("orig", "rust"):
                raise ValueError(f"bad schedule item: {item}")
            out.append((engine, item))
        return out
    schedule: list[tuple[str, str]] = []
    for i in range(1, pairs + 1):
        schedule.append(("orig", f"orig_{i}"))
        schedule.append(("rust", f"rust_{i}"))
    return schedule


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--pairs", type=int, default=3)
    ap.add_argument("--schedule", default=None, help="comma list e.g. orig_1,rust_1")
    ap.add_argument("--max-sim-time", type=float, default=3600.0)
    ap.add_argument("--port", type=int, default=7000)
    ap.add_argument("--server-timeout", type=float, default=90.0)
    ap.add_argument("--cap-seconds", type=float, default=7200.0)
    args = ap.parse_args()
    args.schedule = build_schedule(args.pairs, args.schedule)

    tag_dir = ART_ROOT / args.tag
    tag_dir.mkdir(parents=True, exist_ok=True)
    if (tag_dir / "manifest.json").exists():
        raise FileExistsError(f"tag already exists: {tag_dir}")
    manifest = collect_manifest(args, tag_dir)
    write_json(tag_dir / "manifest.json", manifest)
    print(f"[harness] tag={args.tag} schedule={args.schedule} max_sim_time={args.max_sim_time:g} "
          f"port={args.port} head={manifest['git_head'][:7]} exe={manifest['hashes']['exe_sha256'][:12]}", flush=True)
    print(f"[harness] exe_sha256={manifest['hashes']['exe_sha256']} jar_sha256={manifest['hashes']['jar_sha256']}", flush=True)
    for order, (engine, label) in enumerate(args.schedule, start=1):
        print(f"[harness] {now_iso()} start order={order} {label} ({engine})", flush=True)
        meta = run_case(engine, label, order, args, tag_dir, manifest)
        gc = meta.get("gc") or {}
        print(
            f"[harness] {now_iso()} done {label}: main_exit={meta['main_exit_code']} "
            f"external_wall={meta['main_wall_seconds_external']}s episode_wall={meta['episode_wall_seconds']}s "
            f"cpu_mean={meta['cpu'].get('mean_pct')}% "
            + (f"gc_total={gc.get('pause_total_s')}s gc_max_ms={gc.get('pause_max_ms')}ms gc_n={gc.get('event_count')}"
               if engine == "orig" else ""),
            flush=True,
        )
    print(f"[harness] {now_iso()} all runs complete: {tag_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
