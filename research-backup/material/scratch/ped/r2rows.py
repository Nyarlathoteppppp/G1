import json,glob,re
for f in sorted(glob.glob("/tmp/claude-0/s/952302915169/scratchpad/final/r2/loop_crossing_*.txt")):
    for l in open(f):
        l=l.strip()
        if l.startswith("{") and '"seed"' in l:
            r=json.loads(l)
            if r["seed"] in (1009,1010,1014,1029,1031,1032,1033,1034,1036,1038) or not r["success"]: print({k:r[k] for k in ("seed","success","mode","time_s","path_m","goal_distance_m","fallen","min_pedestrian_gap_m","standing_s")}, [ (c["t"],c["what"],c["approach"]) for c in r["collisions"]] if r["collisions"] else "")
