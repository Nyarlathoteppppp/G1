"""pairs.py K SPACING OFFSETS SPEEDS [SEEDS]: K people abreast come head-on in the empty hall (10 m wide)."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
K = int(sys.argv[1]); f = lambda s: [float(x) for x in s.split(",")]
t0 = time.time(); tot = hit = 0
for d in f(sys.argv[2]):
    for off in f(sys.argv[3]):
        for v in f(sys.argv[4]):
            for seed in (f(sys.argv[5]) if len(sys.argv) > 5 else [0]):
                y = off + d * (np.arange(K) - (K - 1) / 2)
                w = hall(*[route([(11.5, q), (-1.7, q)], v, 3.0) for q in y])
                r = run(w, (10, 0), seed=int(seed), max_time=3 + 13 / v, stop_at_contact=True); tot += 1; hit += bool(r["contacts"])
                show(f"{K} abreast d={d} y={off} v={v} seed={int(seed)}", r)
                if time.time() - t0 > 200: print("STOP"); print(tot, "runs", hit, "contacts"); sys.exit()
print(tot, "runs", hit, "contacts", round(time.time() - t0), "s")
