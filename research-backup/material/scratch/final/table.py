"""Numbers of an evaluation round for BENCHMARKS.md.   table.py ROUND"""
import sys, json, glob, numpy as np
from pathlib import Path
D = Path("/tmp/claude-0/s/952302915169/scratchpad/final", sys.argv[1])
def rows(pattern):
    out = []
    for f in sorted(glob.glob(str(D / pattern))):
        for l in open(f):
            try: r = json.loads(l)
            except ValueError: continue
            if isinstance(r, dict) and "seed" in r: out.append(r)
    return out
p = lambda v, q: "-" if not len(v) else "/".join(f"{x:.2f}" for x in np.percentile(v, q))
for kind in ("loop", "depth"):
    for scene in ("office", "crossing", "ledge", "corridor"):
        r = rows(f"{kind}_{scene}_[0-9]*.txt")
        if not r: continue
        ok = [x for x in r if x["success"]]
        c = [(x["seed"], k.get("what"), k.get("approach")) for x in r for k in x["collisions"]]
        print(f"{kind} {scene}: {len(ok)}/{len(r)} ok, arrived {sum(x['mode'] == 'arrived' for x in r)}, fallen {sum(x['fallen'] for x in r)}, contacts {c}, time P50/95/max {p([x['time_s'] for x in ok], [50, 95, 100])},"
              f" path P50/max {p([x['path_m'] for x in ok], [50, 100])}, clearance min/P5/P50 {p([x['min_clearance_m'] for x in r], [0, 5, 50])}, goal max {max(x['goal_distance_m'] for x in ok):.3f}, odo max cm {p([x['odometry_max_cm'] for x in r], [50, 100])}, standing max {max(x['standing_s'] for x in r)}")
        for x in r:
            if not x["success"] or x["collisions"]: print("   ", {k: x[k] for k in ("seed", "start", "mode", "time_s", "goal_distance_m", "collisions", "fallen", "min_pedestrian_gap_m")})
        g = [x["min_pedestrian_gap_m"] for x in r if x.get("min_pedestrian_gap_m") is not None]
        if g: print("    nearest person", p(g, [0, 5, 50]))
r = rows("near.txt")
for scene in sorted({x["scene"] for x in r}):
    for depth in (False, True):
        g = [x for x in r if x["scene"] == scene and x["depth"] == depth]
        if g: print(f"near {scene} depth={depth}: ok {sum(x['success'] for x in g)}/{len(g)}, arrived {sum(x['mode'] == 'arrived' for x in g)}, runs with contact {sum(bool(x['collisions']) for x in g)}, fallen {sum(x['fallen'] for x in g)}, clearance min {min(x['min_clearance_m'] for x in g)}, time P50 {np.median([x['time_s'] for x in g if x['success']] or [np.nan]):.1f}, cameras {sorted({x['camera']['state'] for x in g})}, tilt max {max(x['camera']['tilt_deg'] for x in g)}, rms {[x['camera']['rms_mm'] for x in g if x['camera']['rms_mm']]}")
