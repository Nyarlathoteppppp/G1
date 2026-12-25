"""cost.py PEOPLE..: time of update() with many people walking about in a cluttered room; medians per part"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from false1 import clutter
from mix import stroll
for N in [int(a) for a in sys.argv[1:]]:
    W = clutter(); rng = np.random.default_rng(3); ppl = [stroll(W, rng, 6.0, (-2.0, -4.0, 6.0, 4.0)) for _ in range(N)]; R = []; w = []; cl = []
    for f in simulate(W, ppl, 6.0, lambda t: (1.0 + 0.3 * t, 0.0, 0.0)):
        s = f["st"]
        if f["t"] > 2: R.append((s.ms_rays, s.ms_update, s.ms_near, s.ms_ground, s.ms_esdf, s.ms_tracks, s.ms_total)); w.append(sum(HAS_WALKS and k.walks for k in f["m"].tracks)); cl.append(len(f["m"].tracks))
    R = np.array(R); print(f"{N:2d} people, tracks {np.mean(cl):.1f} walking {np.mean(w):.1f}: p50 rays {np.median(R[:,0]):.1f} update {np.median(R[:,1]):.1f} near {np.median(R[:,2]):.1f} ground {np.median(R[:,3]):.1f} esdf+blind {np.median(R[:,4]):.1f} tracks {np.median(R[:,5]):.1f} total {np.median(R[:,6]):.1f} | p10 update {np.quantile(R[:,1],.1):.1f} esdf {np.quantile(R[:,4],.1):.1f} tracks {np.quantile(R[:,5],.1):.1f} total {np.quantile(R[:,6],.1):.1f} | p95 tracks {np.quantile(R[:,5],.95):.1f} total {np.quantile(R[:,6],.95):.1f} max total {R[:,6].max():.1f} ms", flush=True)
