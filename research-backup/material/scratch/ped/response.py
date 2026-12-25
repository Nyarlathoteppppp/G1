"""Displacement of the walking robot after a new command, averaged over the phase of the step cycle, next to what the planner expects."""
import sys, json
import numpy as np
from realtime.simulation.robot import G1Robot
from realtime.simulation.world import World
w = World(name="floor", start=(0., 0., 0.), goal=(5., 0., None)); w.floor(-20, -20, 20, 20)
cases = {"rest>forward .5": ((0, 0, 0), (.5, 0, 0)), "rest>left .3": ((0, 0, 0), (0, .3, 0)), "rest>back .3": ((0, 0, 0), (-.3, 0, 0)), "rest>.5 .3": ((0, 0, 0), (.5, .3, 0)), "rest>turn .6": ((0, 0, 0), (0, 0, .6)),
         "forward>stop": ((.5, 0, 0), (0, 0, 0)), "forward>back": ((.5, 0, 0), (-.3, 0, 0)), "left>right": ((0, .3, 0), (0, -.3, 0)), "forward>left": ((.5, 0, 0), (0, .3, 0)), ".25>.5": ((.25, 0, 0), (.5, 0, 0)), "rest>.25": ((0, 0, 0), (.25, 0, 0)), "rest>.6": ((0, 0, 0), (.6, 0, 0)), "rest>.8": ((0, 0, 0), (.8, 0, 0)), "rest>back .5": ((0, 0, 0), (-.5, 0, 0)), "rest>left .5": ((0, 0, 0), (0, .5, 0))}
lag_v, lag_w, acc = .35, .15, (.8, .5, 1.5)
def model(a, b, T=3.0, dt=.02):
    v = np.array(a, float); p = np.zeros(3); out = []
    for k in range(int(T / dt)):
        for i in range(3):
            tau = lag_w if i == 2 else lag_v; d = (b[i] - v[i]) * (1 - np.exp(-dt / tau)); v[i] += np.clip(d, -acc[i] * dt, acc[i] * dt)
        c, s = np.cos(p[2]), np.sin(p[2]); p += np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]) * dt; out.append(p.copy())
    return np.array(out)
r = G1Robot(w); at = [.2, .4, .6, .8, 1.0, 1.2, 1.6, 2.0, 2.4]; res = {}
for name, (a, b) in cases.items():
    runs = []
    for k in range(8):
        r.reset((0., 0., 0.)); r.command = np.zeros(3)
        while r.t < 2.4: r.step()
        r.command = np.array(a, float)
        while r.t < 5.6 + .1 * k: r.step()
        p0, t0 = r.pose(), r.t; r.command = np.array(b, float); q = []
        while r.t < t0 + 2.42:
            r.step(); q.append((r.t - t0, *r.pose()))
        q = np.array(q); d = q[:, 1:3] - p0[:2]; c, s = np.cos(p0[2]), np.sin(p0[2])
        l = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], np.unwrap(q[:, 3]) - p0[2]])
        runs.append(np.array([l[np.searchsorted(q[:, 0], x)] for x in at]))
    runs = np.array(runs); m = model(a, b); e = np.array([m[int(x / .02) - 1] for x in at])
    ax = [0, 1, 2]
    print(name, "| fallen", r.fallen)
    for i, n in enumerate(("x", "y", "yaw")):
        if abs(a[i]) + abs(b[i]) < 1e-9: continue
        print(f"   {n:3s} measured " + " ".join(f"{v:6.2f}" for v in runs[:, :, i].mean(0)) + "   spread " + " ".join(f"{v:4.2f}" for v in runs[:, :, i].std(0)))
        print(f"       expected " + " ".join(f"{v:6.2f}" for v in e[:, i]), flush=True)
    res[name] = runs.tolist()
json.dump(dict(at=at, cases={k: v for k, v in cases.items()}, runs=res), open(sys.argv[1], "w"))
