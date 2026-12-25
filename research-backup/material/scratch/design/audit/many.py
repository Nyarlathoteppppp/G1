"""Planar runs with one option set. many.py OUT.jsonl OPT SCENE FIRST N NOISES(a,b,..) [key=value ...]; skips what is there, stops after 105 s"""
import sys, time, json, os
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2
out, opt, scene, first, n, noises = sys.argv[1], dict(getattr(B2, sys.argv[2])), sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), [int(x) for x in sys.argv[6].split(",")]
for kv in sys.argv[7:]:
    k, v = kv.split("="); opt[k] = type(opt[k])(eval(v))
have = {(r["seed"], r["noise"]) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
t0 = time.time(); left = 0
for z in noises:
    for s in range(first, first + n):
        if (s, z) in have: continue
        if time.time() - t0 > 105: left += 1; continue
        r = B2.run(scene, s, opt, noise=z); L = r.pop("log")
        k = (L.shape[1] - 7) // 2; q = L[:, 1:3]; m = {}
        # passes of the two walkers who do not give way, and how far beside their line the robot was then
        ev = []
        if scene == "crossing":
            for j in (0, 2):
                P = L[:, 7 + 2 * j:9 + 2 * j]; d = q - P; V = np.gradient(P, axis=0); along = (d * V).sum(1)
                for i in range(1, len(L)):
                    if along[i - 1] > 0 >= along[i] and V[i] @ V[i - 1] > 0 and np.linalg.norm(d[i]) < 1.5: ev.append((round(L[i, 0], 2), j, round(abs(float(d[i, 0])), 2)))
        r["passes"] = ev; r["still"] = round(float((np.hypot(L[:, 4], L[:, 5]) < .05).sum() * .1), 1)
        with open(out, "a") as f: f.write(json.dumps(r) + "\n")
print("left", left, round(time.time() - t0, 1), "s")
