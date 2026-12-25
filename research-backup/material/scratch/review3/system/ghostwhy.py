"""The doorway again: which voxels keep the free doorway closed, and what the tracker knew when he left. ghostwhy.py STAND DIR SEED FAR T,T,..."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
from realtime import _core
OUT = dict(up=(1.5, 2.8), down=(1.5, -2.8), back=(6.0, 2.0), straight=(-1.0, 0.9))
stand, d, seed, far = float(sys.argv[1]), sys.argv[2], int(sys.argv[3]), float(sys.argv[4]); when = [float(x) for x in sys.argv[5].split(",")]
w = hall(route([(6.0, 2.0), (3.5, 0.0), OUT[d], (OUT[d][0] - 3 * (d != "back") + 1.5 * (d == "back"), OUT[d][1])], 1.0, 0.0, stops=[(3.20, stand)]), box=(-3, -4, far, 4), walls=DOOR)
leave = 3.2 + stand; maps = []
class Spy(_core.LocalMap):
    def __init__(self, *a): super().__init__(*a); maps.append(self)
class Proxy:
    def __getattr__(self, k): return Spy if k == "LocalMap" else getattr(_core, k)
import mid; mid._core = Proxy()
real = Spy.update; hist = []
def hook(t, body, view, nav, out):
    if leave - 0.3 < t < leave + 1.6: hist.append((t - leave, w.walkers[0].p.copy(), [(k.id, np.array(k.position).round(2), np.array(k.velocity).round(2), k.hits, k.walks) for k in view.tracks]))
    for q in when:
        if abs(t - leave - q) < 0.05:
            vox = np.asarray(maps[0].occupied_voxels(), float).reshape(-1, 4)
            m = (np.abs(vox[:, 0] - 3.3) < 0.45) & (np.abs(vox[:, 1]) < 0.42) & (vox[:, 2] > 0.06)
            print(f"{q:4.1f} s after he left (robot at {body.q.round(2)}): occupied voxels in the free doorway {m.sum()}, x {vox[m,0].min() if m.any() else 0:.2f}..{vox[m,0].max() if m.any() else 0:.2f} y {vox[m,1].min() if m.any() else 0:.2f}..{vox[m,1].max() if m.any() else 0:.2f}, heights {np.unique((vox[m,2]*10).astype(int)/10)} odds {np.round(np.percentile(vox[m,3],[10,50,90]),1) if m.any() else 0}  mode {out.mode.value} {out.note}")
            state, o = np.asarray(view.state), view.grid_origin
            for y in np.arange(0.6, -0.61, -0.1):
                print(f"   {y:5.2f} " + "".join(" .#v"[state[int((y - o[1]) / 0.05 + 1e-6) , int((x + 0.025 - o[0]) / 0.05)]] for x in np.arange(2.6, 4.6, 0.05)))
r = run(w, (7, 0), seed=seed, max_time=leave + max(when) + 0.3, hook=hook); show("doorway", r)
print("track history around the moment at which he left (time after leaving, true position, tracks id/pos/vel/hits/walks)")
for h in hist[::1]: print(f"{h[0]:5.2f} {h[1].round(2)}", h[2])
