import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, hybrid as H
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
seed, t0, t1, st, noise = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5]); L, T = [], []
h = H.Real(seed, noise); keep = {}
class K(H.Real):
    def __call__(self, t, *a):
        v = super().__call__(t, *a); keep[round(t, 2)] = v; return v
r = B2.run("crossing", seed, B2.FULL, noise=noise, glog=L, trace=T, max_time=t1 + .3, hook=K(seed, noise), live=H.Live)
pic = [float(x) for x in sys.argv[6].split(",")] if len(sys.argv) > 6 else []
for x in T:
    if x["t"] < t0 or x["t"] > t1 or abs((x["t"] - t0) / st - round((x["t"] - t0) / st)) > .05: continue
    g = min(L, key=lambda y: abs(y[0] - x["t"] - .04)); P = [p for p, _ in x["people"]]
    print(f"{x['t']:6.2f} at {x['q'].round(2)} cmd {x['out'].command.round(2)} lim {x['out'].speed_limit:.2f} clr {x['out'].clearance:.2f} {x['out'].mode.value} {x['out'].note} | gate {np.round(g[3:6], 2)} {g[2]} | walkers {[p.round(2).tolist() for p in P]} moving {[round(float(np.linalg.norm(v)), 2) for _, v in x['people']]} tracks {[(k.position.round(2).tolist(), round(float(np.linalg.norm(k.velocity)), 2), k.hits) for k in x['tracks']]}")
for tp in pic:
    k = min(keep, key=lambda z: abs(z - tp)); v = keep[k]; x = min(T, key=lambda y: abs(y["t"] - k)); q = x["q"]; P = [p for p, _ in x["people"]]; s = v.state
    print("--- map at", k, "robot", q.round(2), "walkers", [p.round(2).tolist() for p in P])
    for y in np.arange(q[1] + 1.4, q[1] - 1.41, -.1):
        row = ""
        for X in np.arange(q[0] - 1.6, q[0] + 1.61, .05):
            a, b = int(np.floor((y - v.grid_origin[1]) / .05)), int(np.floor((X - v.grid_origin[0]) / .05)); c = s[a, b]
            dw = [np.hypot(*(p - [X, y])) for p in P]; j = int(np.argmin(dw)); cs, sn = np.cos(q[2]), np.sin(q[2]); e = np.array([cs * (X - q[0]) + sn * (y - q[1]), -sn * (X - q[0]) + cs * (y - q[1])]); body = min(np.hypot(*(e - d[:2])) - d[2] for d in D)
            row += "R" if body < 0 else ("w" if c >= 2 else str(j)) if dw[j] < .22 else "?" if c == 0 else "#" if c >= 2 else "."
        print(row)
