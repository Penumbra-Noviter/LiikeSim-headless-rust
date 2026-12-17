#!/usr/bin/env python
"""Analyze paired benchmark results produced by harness.py.

Reads meta.json per run, parses simulation_steps.csv and (for original runs) gc.log,
writes summary.json and prints Markdown tables. No repository source files are touched.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import statistics
from bisect import bisect_right
from datetime import datetime
from pathlib import Path

ROOT = Path(r"D:\Desktop\ai-course\liikesim-rs")
ART_ROOT = ROOT / "runs" / "paired_bench_20261217"

GC_ABS_RE = re.compile(
    r"^(?P<ts>\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d+[+-]\d{4}): (?P<uptime>[0-9.]+): "
    r"\[(?:Full )?GC .*?, (?P<dur>[0-9]+(?:\.[0-9]+)?) secs\]"
)
FULL_MARK = "[Full GC"


def parse_dt(s: str) -> datetime:
    # Python's fromisoformat handles +08:00; GC log uses +0800
    if re.search(r"[+-]\d{4}$", s):
        s = s[:-2] + ":" + s[-2:]
    return datetime.fromisoformat(s)


def parse_gc_events(gc_path: Path) -> list[tuple[datetime, float, bool]]:
    events: list[tuple[datetime, float, bool]] = []
    if not gc_path.is_file():
        return events
    for line in gc_path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = GC_ABS_RE.match(line)
        if m:
            try:
                ts = parse_dt(m.group("ts"))
            except ValueError:
                continue
            events.append((ts, float(m.group("dur")), FULL_MARK in line))
    events.sort(key=lambda e: e[0])
    return events


def pct(values: list[float], q: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    idx = int(round(q * (len(ordered) - 1)))
    return ordered[max(0, min(len(ordered) - 1, idx))]


def stats(values: list[float]) -> dict[str, object]:
    if not values:
        return {"n": 0}
    out = {
        "n": len(values),
        "median": statistics.median(values),
        "mean": statistics.mean(values),
        "min": min(values),
        "max": max(values),
    }
    if len(values) > 1:
        out["stdev_sample"] = statistics.stdev(values)
    return out


def parse_steps(out_dir: Path) -> dict[str, object]:
    step_path = out_dir / "simulation_steps.csv"
    if not step_path.is_file():
        return {"present": False}
    starts: list[datetime] = []
    walls: list[float] = []
    phases: list[str] = []
    bad_status = bad_error = 0
    with step_path.open("r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            try:
                starts.append(parse_dt(row["request_started_at"]))
                walls.append(float(row["wall_seconds"]))
            except Exception:
                continue
            phases.append(row.get("phase", ""))
            if row.get("status") != "ok":
                bad_status += 1
            if row.get("error"):
                bad_error += 1
    if not walls:
        return {"present": True, "rows": 0}
    starts_sorted = sorted(starts)
    order_idx = sorted(range(len(starts)), key=lambda i: starts[i])
    step_starts = [starts[i] for i in order_idx]
    step_walls = [walls[i] for i in order_idx]
    wall_ms = [w * 1000.0 for w in step_walls]
    control_ms = [walls[i] * 1000.0 for i in range(len(walls)) if phases[i] == "control"]
    preheat_ms = [walls[i] * 1000.0 for i in range(len(walls)) if phases[i] == "preheat"]
    return {
        "present": True,
        "rows": len(walls),
        "status_not_ok": bad_status,
        "error_nonempty": bad_error,
        "t_first": step_starts[0].isoformat(),
        "t_last_end": (step_starts[-1] + __import__("datetime").timedelta(seconds=step_walls[-1])).isoformat(),
        "sum_wall_s": round(sum(step_walls), 6),
        "all_ms": {
            "mean": round(statistics.mean(wall_ms), 4),
            "median": round(statistics.median(wall_ms), 4),
            "p95": round(pct(wall_ms, 0.95) or 0.0, 4),
            "p99": round(pct(wall_ms, 0.99) or 0.0, 4),
            "max": round(max(wall_ms), 4),
        },
        "preheat_ms": {
            "n": len(preheat_ms),
            "mean": round(statistics.mean(preheat_ms), 4) if preheat_ms else None,
            "p95": round(pct(preheat_ms, 0.95) or 0.0, 4) if preheat_ms else None,
            "max": round(max(preheat_ms), 4) if preheat_ms else None,
        },
        "control_ms": {
            "n": len(control_ms),
            "mean": round(statistics.mean(control_ms), 4) if control_ms else None,
            "median": round(statistics.median(control_ms), 4) if control_ms else None,
            "p95": round(pct(control_ms, 0.95) or 0.0, 4) if control_ms else None,
            "p99": round(pct(control_ms, 0.99) or 0.0, 4) if control_ms else None,
            "max": round(max(control_ms), 4) if control_ms else None,
        },
        "_starts": step_starts,
        "_walls": step_walls,
    }


def gc_overlap_with_steps(events: list[tuple[datetime, float, bool]], steps: dict[str, object]) -> dict[str, object]:
    starts: list[datetime] = steps.get("_starts", [])  # type: ignore[assignment]
    walls: list[float] = steps.get("_walls", [])  # type: ignore[assignment]
    if not starts or not events:
        return {"event_count": len(events)}
    t0, t1 = starts[0], starts[-1]
    from datetime import timedelta
    step_ends = [s + timedelta(seconds=w) for s, w in zip(starts, walls)]
    overlap = [0.0] * len(starts)
    in_window_count = 0
    in_window_total = 0.0
    in_window_max = 0.0
    for gs, dur, _full in events:
        ge = gs + timedelta(seconds=dur)
        if ge < t0 or gs > step_ends[-1]:
            continue
        if gs >= t0 and ge <= step_ends[-1]:
            in_window_count += 1
            in_window_total += dur
            in_window_max = max(in_window_max, dur)
        lo = bisect_right(starts, gs) - 1
        i = max(0, lo)
        while i < len(starts) and starts[i] < ge:
            a = max(gs, starts[i])
            b = min(ge, step_ends[i])
            if b > a:
                overlap[i] += (b - a).total_seconds()
            i += 1
    with_ov = [w * 1000.0 for w, ov in zip(walls, overlap) if ov > 0]
    without_ov = [w * 1000.0 for w, ov in zip(walls, overlap) if ov <= 0]
    total_wall = sum(walls)
    total_overlap = sum(overlap)
    worst_idx = max(range(len(walls)), key=lambda i: walls[i])
    return {
        "event_count_in_sim_window": in_window_count,
        "pause_total_in_sim_window_s": round(in_window_total, 6),
        "pause_max_in_sim_window_ms": round(1000.0 * in_window_max, 3),
        "steps_with_gc_overlap": len(with_ov),
        "step_with_gc_mean_ms": round(statistics.mean(with_ov), 3) if with_ov else None,
        "step_without_gc_mean_ms": round(statistics.mean(without_ov), 3) if without_ov else None,
        "step_with_gc_median_ms": round(statistics.median(with_ov), 3) if with_ov else None,
        "step_without_gc_median_ms": round(statistics.median(without_ov), 3) if without_ov else None,
        "gc_overlap_total_s": round(total_overlap, 6),
        "gc_overlap_share_of_step_wall_pct": round(100.0 * total_overlap / total_wall, 4) if total_wall else None,
        "max_step_wall_ms": round(walls[worst_idx] * 1000.0, 3),
        "max_step_gc_overlap_ms": round(overlap[worst_idx] * 1000.0, 3),
    }


def fmt(x: object, nd: int = 2) -> str:
    if x is None:
        return "—"
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return str(x)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="full1")
    args = ap.parse_args()
    tag_dir = ART_ROOT / args.tag
    runs = json.loads((tag_dir / "runs.json").read_text(encoding="utf-8"))
    manifest = json.loads((tag_dir / "manifest.json").read_text(encoding="utf-8"))

    enriched: list[dict[str, object]] = []
    for meta in sorted(runs, key=lambda m: m.get("order", 999)):
        out_dir = Path(meta["main_output_subdir"]) if meta.get("main_output_subdir") else None
        steps = parse_steps(out_dir) if out_dir else {"present": False}
        if meta["engine"] == "orig" and meta.get("gc") and meta["gc"].get("present"):
            run_dir = Path(meta["run_dir"])
            events = parse_gc_events(run_dir / "gc.log")
            meta["gc"]["overlap"] = gc_overlap_with_steps(events, steps)
        ep = meta.get("episode_row") or {}
        row_summary = {
            "label": meta["label"],
            "engine": meta["engine"],
            "order": meta["order"],
            "episode_wall_s": meta.get("episode_wall_seconds"),
            "external_wall_s": meta.get("main_wall_seconds_external"),
            "server_ready_s": meta.get("server_ready_seconds"),
            "cpu_mean_pct": (meta.get("cpu") or {}).get("mean_pct"),
            "cpu_max_pct": (meta.get("cpu") or {}).get("max_pct"),
            "mean_reward": float(ep["mean_reward"]) if ep.get("mean_reward") not in (None, "") else None,
            "merge_speed_ms": float(ep["merge_speed_ms"]) if ep.get("merge_speed_ms") not in (None, "") else None,
            "stop_event_count_sum": float(ep["stop_event_count_sum"]) if ep.get("stop_event_count_sum") not in (None, "") else None,
            "received_bsm_count": float(ep["received_bsm_count"]) if ep.get("received_bsm_count") not in (None, "") else None,
            "steps": {k: v for k, v in steps.items() if not k.startswith("_")},
            "gc": meta.get("gc"),
            "stopped_time": meta.get("stopped_time"),
        }
        enriched.append(row_summary)

    summary = {"tag": args.tag, "manifest": manifest, "runs": enriched, "groups": {}}
    for engine in ("orig", "rust"):
        group = [r for r in enriched if r["engine"] == engine]
        walls = [float(r["episode_wall_s"]) for r in group if r.get("episode_wall_s") is not None]
        ext = [float(r["external_wall_s"]) for r in group if r.get("external_wall_s") is not None]
        summary["groups"][engine] = {
            "episode_wall_s": stats(walls),
            "external_wall_s": stats(ext),
        }
    orig_walls = [float(r["episode_wall_s"]) for r in enriched if r["engine"] == "orig"]
    rust_walls = [float(r["episode_wall_s"]) for r in enriched if r["engine"] == "rust"]
    if orig_walls and rust_walls:
        pairs = []
        for i in range(min(len(orig_walls), len(rust_walls))):
            pairs.append(orig_walls[i] / rust_walls[i])
        summary["speedup"] = {
            "pairwise_episode_wall_ratios": pairs,
            "pairwise_median": statistics.median(pairs),
            "median_ratio": statistics.median(orig_walls) / statistics.median(rust_walls),
            "mean_ratio": statistics.mean(orig_walls) / statistics.mean(rust_walls),
            "min_ratio": min(orig_walls) / max(rust_walls),
            "max_ratio": max(orig_walls) / min(rust_walls),
        }
    gc_rows = []
    for r in enriched:
        if r["engine"] == "orig" and r.get("gc") and r["gc"].get("present"):
            gc = r["gc"]
            wall = r["episode_wall_s"] or 0.0
            gc_rows.append({
                "label": r["label"],
                "event_count": gc.get("event_count"),
                "young_count": gc.get("young_count"),
                "full_count": gc.get("full_count"),
                "pause_total_s": gc.get("pause_total_s"),
                "pause_share_pct": round(100.0 * gc["pause_total_s"] / wall, 5) if wall else None,
                "pause_max_ms": gc.get("pause_max_ms"),
                "pause_p95_ms": gc.get("pause_p95_ms"),
                "stopped_total_s": (r.get("stopped_time") or {}).get("total_s"),
                "overlap": gc.get("overlap"),
            })
    summary["gc_runs"] = gc_rows
    if gc_rows:
        total_gc = sum(g["pause_total_s"] or 0.0 for g in gc_rows)
        total_wall = sum(float(r["episode_wall_s"]) for r in enriched if r["engine"] == "orig")
        summary["gc_aggregate"] = {
            "runs": len(gc_rows),
            "pause_total_s_sum": round(total_gc, 6),
            "wall_s_sum": round(total_wall, 3),
            "pause_share_pct": round(100.0 * total_gc / total_wall, 5) if total_wall else None,
            "max_pause_ms": max((g["pause_max_ms"] or 0.0) for g in gc_rows),
        }
    (tag_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # console tables
    print(f"## {args.tag}  ({manifest['git_head'][:7]})")
    print("| label | engine | order | episode_wall_s | external_wall_s | mean_reward | stop | cpu_mean% |")
    print("|---|---|---:|---:|---:|---:|---:|---:|")
    for r in enriched:
        print(f"| {r['label']} | {r['engine']} | {r['order']} | {fmt(r['episode_wall_s'],3)} | "
              f"{fmt(r['external_wall_s'],3)} | {fmt(r['mean_reward'],4)} | {fmt(r['stop_event_count_sum'],0)} | {fmt(r['cpu_mean_pct'],2)} |")
    print("\n| group | n | median | mean | min | max | stdev |")
    print("|---|---:|---:|---:|---:|---:|---:|")
    for eng in ("orig", "rust"):
        s = summary["groups"][eng]["episode_wall_s"]
        print(f"| {eng} wall_s | {s.get('n')} | {fmt(s.get('median'),3)} | {fmt(s.get('mean'),3)} | {fmt(s.get('min'),3)} | {fmt(s.get('max'),3)} | {fmt(s.get('stdev_sample'),3)} |")
    if "speedup" in summary:
        sp = summary["speedup"]
        print(f"\nSpeedup: pairwise ratios={[round(x,2) for x in sp['pairwise_episode_wall_ratios']]} "
              f"median_ratio={sp['median_ratio']:.2f} mean_ratio={sp['mean_ratio']:.2f} "
              f"min/max observed={sp['min_ratio']:.2f}/{sp['max_ratio']:.2f}")
    if gc_rows:
        print("\n| gc | events | young/full | total_s | share% | max_ms | p95_ms | stopped_total_s | in-sim-window pauses | step overlap share% |")
        print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for g in gc_rows:
            ov = g.get("overlap") or {}
            print(f"| {g['label']} | {g['event_count']} | {g['young_count']}/{g['full_count']} | {fmt(g['pause_total_s'],4)} | "
                  f"{fmt(g['pause_share_pct'],4)} | {fmt(g['pause_max_ms'],3)} | {fmt(g['pause_p95_ms'],3)} | {fmt(g['stopped_total_s'],4)} | "
                  f"{ov.get('event_count_in_sim_window')}/{fmt(ov.get('pause_total_in_sim_window_s'),4)}s | {fmt(ov.get('gc_overlap_share_of_step_wall_pct'),4)} |")
        agg = summary["gc_aggregate"]
        print(f"\nGC aggregate: {agg['runs']} runs, total pause sum={agg['pause_total_s_sum']} s of {agg['wall_s_sum']} s wall "
              f"({agg['pause_share_pct']}%), max pause={agg['max_pause_ms']} ms")
    print("\nStep-level (simulation_steps.csv):")
    print("| label | rows | sum_wall_s | step_mean_ms | step_p50_ms | step_p95_ms | step_p99_ms | step_max_ms | control_mean_ms | control_p99_ms | max_step_gc_overlap_ms |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for r in enriched:
        st = r["steps"]
        a = st.get("all_ms", {})
        ctl = st.get("control_ms", {})
        ov = ((r.get("gc") or {}).get("overlap") or {})
        print(f"| {r['label']} | {st.get('rows')} | {fmt(st.get('sum_wall_s'),3)} | {fmt(a.get('mean'),3)} | {fmt(a.get('median'),3)} | "
              f"{fmt(a.get('p95'),3)} | {fmt(a.get('p99'),3)} | {fmt(a.get('max'),3)} | {fmt(ctl.get('mean'),3)} | {fmt(ctl.get('p99'),3)} | "
              f"{fmt(ov.get('max_step_gc_overlap_ms'),3)} |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
