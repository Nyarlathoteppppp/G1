"""Somebody comes, stands for STAND seconds 2.2 m in front of a robot that stands still, and leaves. Obstacle cells within 0.6 m of where he stood, after he has gone.
Real scans, real map (tests/test_people.py: watch). FAR: distance of the walls: nothing comes back from behind him if they are far away."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
import realtime.tests.test_people as T
stand, far = float(sys.argv[1]), float(sys.argv[2]); seeds = int(sys.argv[3]); tot = []
t0 = time.time()
for ang in map(float, sys.argv[4].split(",")):
    for seed in range(seeds):
        a = np.radians(ang); P = np.array([2.2, 0.0])
        w = World(name="open").floor(-far - 1, -far - 1, far + 1, far + 1).wall(-far, -far, far, -far).wall(-far, far, far, far).wall(-far, -far, -far, far).wall(far, -far, far, far)
        w.walkers = [route([P + [0, 2.5], P, P + 6 * np.array([np.cos(a), np.sin(a)])], 1.0, 0.5, stops=[(2.5, stand)])]
        leave = 0.5 + 2.5 + stand; out = {}
        for t, local, p, v in T.watch(w, leave + 5.2, seed):
            for d in (2.0, 5.0):
                if abs(t - leave - d) < 0.05:
                    q = T.obstacles(local); out[d] = int((np.linalg.norm(q - P, axis=1) < 0.6).sum())
                    if d == 2.0: first = q[np.linalg.norm(q - P, axis=1) < 0.6] - P
        tot.append(out); ext = "" if not len(first) else f"cells from x {first[:,0].min():+.2f}..{first[:,0].max():+.2f} y {first[:,1].min():+.2f}..{first[:,1].max():+.2f} around where he stood"
        print(f"leaves towards {ang:4.0f} deg, seed {seed}: obstacle cells left 2 s later {out[2.0]:3d}, 5 s later {out[5.0]:3d}  {ext}", flush=True)
        if time.time() - t0 > 190: sys.exit()
x = np.array([[o[2.0], o[5.0]] for o in tot]); print(f"stood {stand} s, walls at {far} m: runs {len(x)}, with cells left after 2 s {int((x[:,0] > 0).sum())}, after 5 s {int((x[:,1] > 0).sum())}, mean cells {x.mean(0).round(1)}", round(time.time() - t0), "s")
