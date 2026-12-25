import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from static2 import S
name, v = sys.argv[1], float(sys.argv[2]); make, who = [x for n, x in S.items() if name in n][0]
walking = {}
for f in simulate(make(), [who(v)], min(1.0 + 7.0 / v, 8.0)):
    m = f["m"]; c = m.take_cleared(); p = f["people"][0]
    flip = [k for k in m.tracks if k.walks and not walking.get(k.id)]
    for k in m.tracks: walking[k.id] = k.walks
    now = mask(m); q = centres(now); near = int((np.linalg.norm(q - p, axis=1) < 0.7).sum())
    k0 = [(k.id, k.hits, k.walks, np.round(k.position - p, 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2)) for k in m.tracks]
    if flip or any(k.hits <= 4 for k in m.tracks) or "-v" in sys.argv:
        hi = c[(c[:, 2] * CELL > 0.1)] if len(c) else c
        cc = (hi[:, :2] + 0.5) * CELL if len(hi) else np.zeros((0, 2))
        print(f"{f['t']:.1f} person {np.round(p, 2)} flip {[k.id for k in flip]} tracks {k0} cleared voxels {len(hi)} x {cc[:,0].min(initial=9):.2f}..{cc[:,0].max(initial=-9):.2f} y {cc[:,1].min(initial=9):.2f}..{cc[:,1].max(initial=-9):.2f} obstacles within .7 m: {near}")
