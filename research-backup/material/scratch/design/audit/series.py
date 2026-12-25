"""series.py VARIANT SCENE FIRST N NOISES: planar runs, skips what is there, stops after 105 s.
bench: as in the repository. timing: with the delays of the full simulation. real: real LocalMap and tracker as well. noghost: tracks and blind corners of the real map, but the static map of the hall."""
import sys, time, json, os
import numpy as np
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"
sys.path.insert(0, A)
import bench2 as B2, hybrid as H
from dataclasses import replace
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]
E._starts = lambda scene, n: S
var, scene, first, n, noises = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), [int(x) for x in sys.argv[5].split(",")]
class NoGhost(H.Real):
    def __call__(self, t, body, people, hall, eyes, still):
        v = super().__call__(t, body, people, hall, eyes, still); h = hall.view(t, body.q[:2], [], still)
        return type(h)(t, h.state, None, h.esdf, h.grid_origin, h.config, v.tracks, v.blind)
out = A + f"ser/{var}_{scene}.jsonl"
have = {(r["seed"], r["noise"]) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
t0 = time.time(); left = 0
for z in noises:
    for s in range(first, first + n):
        if (s, z) in have: continue
        if time.time() - t0 > 80: left += 1; continue
        tr = []; kw = {}
        if var in ("real", "fixed", "noghost"): kw = dict(hook=(NoGhost if var == "noghost" else H.Real)(s, z), live=None if var == "noghost" else H.Live)
        r = B2.run(scene, s, B2.BENCH if var == "bench" else B2.FULL, noise=z, trace=tr, **kw); L = r.pop("log")
        q = L[:, 1:3]; ev = []
        for j in (0, 2):
            P = L[:, 7 + 2 * j:9 + 2 * j]; d = q - P; V = np.gradient(P, axis=0); along = (d * V).sum(1)
            for i in range(1, len(L)):
                if along[i - 1] > 0 >= along[i] and V[i] @ V[i - 1] > 0 and np.linalg.norm(d[i]) < 1.5: ev.append((round(L[i, 0], 2), j, round(abs(float(d[i, 0])), 2)))
        r["passes"] = ev; r["still"] = round(float((np.hypot(L[:, 4], L[:, 5]) < .05).sum() * .1), 1)
        T = [x for x in tr if x["t"] > 6.2]; c = np.array([x["out"].command for x in T]); r["planned_zero"] = round(float((np.hypot(c[:, 0], c[:, 1]) < .06).sum() * .1), 1)
        lim = np.array([x["out"].speed_limit for x in T]); r["slow_limit"] = round(float((lim < .3).sum() * .1), 1); r["cmd"] = round(float(np.hypot(c[:, 0], c[:, 1]).mean()), 3)
        r["flips"] = int((np.linalg.norm(np.diff(c[:, :2], axis=0), axis=1) > .35).sum()); r["n"] = len(T)
        with open(out, "a") as f: f.write(json.dumps(r) + "\n")
print("left", left, round(time.time() - t0, 1), "s", flush=True)
