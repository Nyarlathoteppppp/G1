"""doorway.py STANDS DIRS SEEDS [FAR]: a man stands in a 0.95 m doorway for STAND s and leaves. When does the robot get through? Ghost cells in the doorway."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
import realtime.tests.test_people as T
OUT = dict(up=(1.5, 2.8), down=(1.5, -2.8), back=(6.0, 2.0), straight=(-1.0, 0.9)); far = float(sys.argv[4]) if len(sys.argv) > 4 else 10
class Done(Exception): pass
t0 = time.time(); rows = []
for stand in map(float, sys.argv[1].split(",")):
    for d in sys.argv[2].split(","):
        for seed in map(int, sys.argv[3].split(",")):
            w = hall(route([(6.0, 2.0), (3.5, 0.0), OUT[d], (OUT[d][0] - 3 * (d != "back") + 1.5 * (d == "back"), OUT[d][1])], 1.0, 0.0, stops=[(3.20, stand)]), box=(-3, -4, far, 4), walls=DOOR)
            if len(sys.argv) > 5: w.box(-3, -4, 2.7, far, 4, 2.8, label="ceiling")
            leave = 3.2 + stand; info = dict(ghost={}, through=None)
            def hook(t, body, view, nav, out):
                if t > leave and body.q[0] > 4.4 and info["through"] is None: info["through"] = t; raise Done
                for q in (3.0, 6.0, 12.0, 20.0):
                    if abs(t - leave - q) < 0.05:
                        iy, ix = np.nonzero(np.asarray(view.state) == 2); c = np.column_stack([ix, iy]) * 0.05 + view.grid_origin + 0.025
                        info["ghost"][q] = int(((np.abs(c[:, 0] - 3.3) < 0.45) & (np.abs(c[:, 1]) < 0.40)).sum())
            try: r = run(w, (7, 0), seed=seed, max_time=leave + 40, hook=hook); end = r["mode"] + f" after {r['time_s'] - leave:.1f} s"
            except Done: end = f"through the door {info['through'] - leave:5.1f} s after he left"
            rows.append((stand, d, seed, info["through"])); print(f"stands {stand:4.0f} s, leaves {d:8s} seed {seed}: {end:38s} obstacle cells in the free doorway N s after he left: {info['ghost']}", flush=True)
            if time.time() - t0 > 195: print("STOP"); sys.exit()
