import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from gaps import wander, KIND
from duo import hull_open
seed, a, b, kind, total = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], float(sys.argv[5]); two = 2 if "two" in sys.argv else 1
rng = np.random.default_rng(seed); ppl = [wander(rng, total, legs="legs" in sys.argv, **KIND[kind]) for _ in range(two)]
for f in simulate(hall(), ppl, b, seed=seed):
    if f["t"] < a: continue
    dyn = np.zeros(len(f["xyz"]), bool); dyn[f["m"].dynamic_index] = True; s = []
    for i in range(len(ppl)):
        w = f["who"] == i; d, c = cover(f, i); s.append(f"{'BA'[i]} {np.round(f['people'][i], 2)} v {np.round(f['vel'][i], 2)} returns {w.sum()} moving {(w & dyn).sum()} open {hull_open(f, i):.2f} cells {c}")
    cl = f["m"].take_cleared()
    print(f"{f['t']:.1f} " + " | ".join(s) + f" | others moving {(dyn & (f['who'] < 0)).sum()} cleared {len(cl)}")
    for k in f["m"].tracks: print(f"        track {k.id} hits {k.hits} walks {k.walks} p {np.round(k.position, 2)} v {np.round(k.velocity, 2)} |v| {np.linalg.norm(k.velocity):.2f} r {k.radius:.2f} age {f['t'] - k.t:.1f}")
