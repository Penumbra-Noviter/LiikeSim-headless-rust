import csv, json, sys, glob, os
runs = []
for d in sys.argv[1:]:
    for ep in glob.glob(os.path.join(d, "**", "episodes.csv"), recursive=True):
        with open(ep, newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                runs.append(row)
if not runs:
    sys.exit("no episodes.csv found")
cols = ["mean_reward", "vsl_speed_ms", "merge_speed_ms", "ramp_speed_ms",
        "vsl_mean_vehicle_count", "merge_mean_vehicle_count", "ramp_mean_vehicle_count",
        "stop_event_count_sum", "congestion_penalty_sum", "stop_penalty_sum",
        "received_bsm_count", "wall_seconds"]
print(f"共 {len(runs)} 个回合记录")
hdr = " | ".join(f"{c[:18]:>18}" for c in cols)
print(hdr)
for r in runs:
    print(" | ".join(f"{(float(r[c]) if r.get(c) not in (None,'') else float('nan')):18.3f}" for c in cols))
# 统计
import statistics
print("\n=== 分布（原版） ===")
for c in cols[:9] + ["wall_seconds"]:
    vals = [float(r[c]) for r in runs if r.get(c) not in (None, "")]
    if not vals: continue
    print(f"  {c:32s} n={len(vals)} mean={statistics.mean(vals):10.3f} min={min(vals):10.3f} max={max(vals):10.3f} sd={(statistics.pstdev(vals) if len(vals)>1 else 0):8.3f}")
