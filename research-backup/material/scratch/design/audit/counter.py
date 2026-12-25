"""Recorded planning calls of the full simulation once more, with the local map as it was and with the obstacle cells removed that belong to nobody static.
counter.py FILE...  (a fresh LocalNavigator per call, map = the recorded window of +-2.5 m)"""
import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
from types import SimpleNamespace as NS
from realtime import _core
from realtime.geometry import inv, transform
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance, LocalView
PIL = [(x, y, 0.25) for x in (3.0, 7.0) for y in (3.2, -3.2)]
rows = []; t0 = time.time()
dt = lambda s: np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * .05).astype(np.float32)
for f in sys.argv[1:]:
    o = full(f); G = o.d["T_true_odom"]; I = inv(G); R = I[:2, :2]; goal = transform(I, np.array([[10., 0., 0.]]))[0, :2]
    for i, c in enumerate(o.d["calls"]):
        if o.t[i] < 6.2 or c["path"] is None or len(c["path"]) < 2 or c["mode"] not in ("goto", "waiting"): continue
        s = c["state"]; jj, ii = np.nonzero(s >= 2)
        w = transform(G, np.column_stack([c["origin"][0] + (ii + .5) * .05, c["origin"][1] + (jj + .5) * .05, np.zeros(len(ii))]))[:, :2]
        st = (w[:, 0] < -1.8) | (w[:, 0] > 11.8) | (np.abs(w[:, 1]) > 4.8)
        for x, y, r in PIL: st |= np.hypot(w[:, 0] - x, w[:, 1] - y) < r + .12
        # somebody who stands (walker_1 in front of the robot) is a real obstacle
        for j in range(3):
            if np.linalg.norm(o.P[i, j] - o.P[max(0, i - 6), j]) < .1: st |= np.hypot(*(w - o.P[i, j]).T) < .4
        g = ~st; clean = s.copy(); clean[jj[g], ii[g]] = 1
        dg = np.hypot(*(w[g] - o.q[i, :2]).T).min() if g.any() else 9.
        cmds = []
        for m in ((s, clean) if g.any() else (s,)):
            nav = LocalNavigator(NavigatorConfig()); nav.accept(Guidance(o.t[i], np.eye(4), Goal(1, goal, None, ""), c["path"]))
            T = np.eye(4); a = c["pose"][2]; T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]; T[:2, 3] = c["pose"][:2]
            tr = [NS(position=transform(I, np.array([[*k[0], 0.]]))[0, :2], velocity=R @ k[1], radius=k[2], hits=k[3], t=k[4], covariance=np.diag([0, 0, k[5] / 2, k[5] / 2])) for k in c["tracks"]]
            v = LocalView(c["scan"], m, None, dt(m), np.asarray(c["origin"]), NS(cell=.05, moving_speed=.3), tr, c["blind_pts"])
            out = nav.step(o.t[i], v, T, c["vel"], c["age"], None, c["released"], True); cmds.append((*out.command, out.clearance))
        if len(cmds) == 1: cmds *= 2
        dw = np.linalg.norm(o.P[i][[0, 2]] - o.q[i, :2], axis=1).min()
        rows.append((o.seed, o.t[i], g.sum(), dg, *o.cmd[i], *cmds[0], *cmds[1], dw))
R = np.array(rows); np.save(A + "counter.npy", R)
sp = lambda a: np.hypot(R[:, a], R[:, a + 1])
rec, wi, wo = sp(4), sp(7), sp(11)
print(len(R), "calls", round(time.time() - t0, 1), "s; repeated command equals the recorded one (0.1 m/s) in", np.mean(np.hypot(R[:, 4] - R[:, 7], R[:, 5] - R[:, 8]) < .1).round(3))
m = R[:, 2] > 0
print("calls with ghosts in the window %.2f, within 1 m %.2f" % (m.mean(), (R[:, 3] < 1).mean()))
d = np.hypot(R[:, 7] - R[:, 11], R[:, 8] - R[:, 12])
for name, k in (("all", slice(None)), ("ghosts", m), ("ghosts within 1.5 m", R[:, 3] < 1.5), ("a walker within 2 m", R[:, -1] < 2.0)):
    print(f"{name:22s} n {len(R[k]):5d} | decision differs by > 0.2 m/s without the ghosts: {np.mean(d[k] > .2):.3f} | stands with ghosts {np.mean(wi[k] < .05):.3f}, without {np.mean(wo[k] < .05):.3f} | speed {wi[k].mean():.3f} / {wo[k].mean():.3f} | towards the goal {R[k][:, 7].mean():.3f} / {R[k][:, 11].mean():.3f}")
