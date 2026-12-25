"""Same measure for both simulations: gap between the discs of the planner and each walker, from the 10 Hz traces of the full simulation."""
import json, glob, sys
import numpy as np
S = "/tmp/claude-0/s/952302915169/scratchpad/"
D = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])
from realtime.simulation.world import SCENES
def walkers_along(tr):
    """Positions of all three walkers at the times of the trace. Walker 1 reacts to the robot, so it is replayed with the interpolated way of the robot."""
    w = SCENES["crossing"]().walkers
    t, out = tr[:, 0], []
    dt = 0.0025; n = 0
    T = np.arange(0, t[-1] + dt / 2, dt)
    rx, ry = np.interp(T, t, tr[:, 1]), np.interp(T, t, tr[:, 2])
    k = 0; res = np.zeros((len(t), 3, 2)); vel = np.zeros((len(t), 3, 2))
    for i in range(len(T)):
        for q in w: q.advance(dt, T[i], np.array([rx[i], ry[i]]))
        while k < len(t) and t[k] <= T[i] + dt + 1e-9:
            for j, q in enumerate(w): res[k, j] = q.position(); vel[k, j] = q.velocity(T[i])
            k += 1
    return res, vel
def disc_gap(q, p, r=0.22):
    c, s = np.cos(q[:, 2]), np.sin(q[:, 2])
    best = np.full(len(q), np.inf)
    for x, y, rr in D:
        dx, dy = q[:, 0] + c * x - s * y - p[:, 0], q[:, 1] + s * x + c * y - p[:, 1]
        best = np.minimum(best, np.hypot(dx, dy) - rr - r)
    return best
if __name__ == "__main__":
    out = {}
    for s in range(1000, 1040):
        f = S + f"final/r2/loop/crossing_{s}.npz"
        tr = np.load(f)["trace"]
        P, V = walkers_along(tr)
        g = np.stack([disc_gap(tr[:, 1:4], P[:, j]) for j in range(3)], 1)
        out[s] = dict(tr=tr, P=P, V=V, g=g)
    np.save(S + "design/audit/full_gaps.npy", out, allow_pickle=True)
    for s, o in out.items():
        j = np.unravel_index(np.argmin(o["g"]), o["g"].shape)
        print(s, "rows", len(o["tr"]), "min disc gap per walker", o["g"].min(0).round(3), "at", o["tr"][j[0], 0].round(2), "walker", j[1])
