import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
seed, t0, t1, st = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]); L, T = [], []
r = B2.run("crossing", seed, B2.FULL, noise=int(sys.argv[5]), glog=L, trace=T, max_time=t1 + .5)
for x in T:
    if x["t"] < t0 or x["t"] > t1 or abs((x["t"] - t0) / st - round((x["t"] - t0) / st)) > .05: continue
    g = min(L, key=lambda y: abs(y[0] - x["t"] - .04)); P = [p for p, _ in x["people"]]
    print(f"{x['t']:6.2f} at {x['q'].round(2)} v {x['v'].round(2)} cmd {x['out'].command.round(2)} lim {x['out'].speed_limit:.2f} clr {x['out'].clearance:.2f} {x['out'].mode.value} {x['out'].note} | gate {np.round(g[3:6], 2)} {g[2]} | walkers {[p.round(2).tolist() for p in P]} moving {[round(float(np.linalg.norm(v)), 2) for _, v in x['people']]} tracks {[(k.position.round(2).tolist(), round(float(np.linalg.norm(k.velocity)), 2), k.hits) for k in x['tracks']]}")
