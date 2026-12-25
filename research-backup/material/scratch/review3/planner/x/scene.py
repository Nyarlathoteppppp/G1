"""Author's planar bench with another rule for the gait. scene.py SCENE FIRST RUNS RULE..."""
import sys, time, json, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
from realtime.benchmarks import encounters as E
from realtime.navigation import navigator as N
scene, first, runs = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); old = N.Gaits
for rule in sys.argv[4:]:
    N.Gaits = L.Peak if "peak" in rule else old
    def conf():
        c = L.NavigatorConfig()
        if "none" in rule: c.local.p_turn = 0.0
        if "c0" in rule: c.local.w_change = 0.0
        return c
    if "T2" in rule: E.TURN = 2.0
    elif "T1.5" in rule: E.TURN = 1.5
    else: E.TURN = 1.0
    t0 = time.time(); rows = [E.run(scene, first + k, conf) for k in range(runs)]
    s = E.summary(rows); print(rule, json.dumps(s), "deep", sum(g < -0.05 for r in rows for g in r.get("meetings", [])), "touch", sum(g < 0 for r in rows for g in r.get("meetings", [])), f"{time.time() - t0:.0f} s", flush=True)
