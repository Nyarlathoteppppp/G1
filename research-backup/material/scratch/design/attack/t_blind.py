"""Speed past a pillar that hides somebody, with nobody else about, with somebody who walks behind the robot, or far away to the side."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, numpy as np
from lab import Room, Script
far = dict(none=[], behind=[Script((6.0, -5.0, -0.2), (26.0, 5.0, -0.2))], close=[Script((6.0, -2.0, -0.1), (30.0, 9.0, -0.1))], aside=[Script((6.0, -1.0, -4.0), (30.0, 11.0, -4.0))])
for name, people in far.items():
    for spec in sys.argv[1].split("|"):
        out = []
        for k in range(3):
            tr = []; r = lab.run(dict(hall=Room((-6, -5, 14, 5), pillars=[(4.0, 0.95, 0.45)]), people=[Script(*zip(p.t, *p.r.T)) for p in people], start=(0, 0, 0), goal=(10, 0)), spec, seed=k, max_time=24, trace=tr)
            v = [(x["q"][0], x["v"][0], x["out"].command[0], (x["call"] or {}).get("limit", np.nan)) for x in tr]
            z = np.array([a for a in v if 1.5 < a[0] < 4.0]); out.append((z[:, 1].max(), np.median(z[:, 1]), np.nanmin(z[:, 3]), np.mean(z[:, 2] > z[:, 3] + 0.03), r["gap_m"], len(r["contacts"]), r["wall_m"]))
        o = np.array(out, float)
        print(f"other person {name:7s} | {spec[:40]:40s} speed between x=1.5 and 4: max {o[:,0].max():4.2f} median {np.median(o[:,1]):4.2f} | lowest limit {o[:,2].min():4.2f} | command above the limit in {o[:,3].mean()*100:3.0f} % of the calls | gap {o[:,4].min():5.2f} contacts {int(o[:,5].sum())} wall {o[:,6].min():4.2f}", flush=True)
