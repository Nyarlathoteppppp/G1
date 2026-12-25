"""oracle.py SCENARIO T0,T0,...: which smallest gap to the people a robot could have kept with ONE simple manoeuvre (command A for h seconds, then command B) that
begins at T0, from the state the robot really had then. Same response model and same slew limits as in the closed loop, plus 0.12 s delay."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
from realtime import _core
GAIN, TAU, ACC = np.array([0.98, 0.77, 1.08]), np.array([0.33, 0.33, 0.06]), np.array([0.85, 0.6, 8.0])
D = np.array([(d.x, d.y, d.r) for d in _core.LocalPlannerConfig().footprint])
CMD = [(.5, 0, .6), (.5, 0, -.6), (0, 0, .6), (0, 0, -.6), (.5, 0, 0), (.25, 0, 0), (0, .3, 0), (0, -.3, 0), (-.3, .3, 0), (-.3, -.3, 0), (.5, .3, 0), (.5, -.3, 0), (.5, .3, .6), (.5, -.3, -.6), (-.3, 0, 0), (0, 0, 0)]
def plan(q, v, told, men, world, seconds=8.0, delay=0.12, holds=(0.6, 1.2, 1.8, 2.4, 3.0)):
    """men: function of the time since T0 -> positions (k, 2). Returns the best smallest gap and the manoeuvre."""
    combos = [(a, b, h) for a in CMD for b in CMD for h in holds]
    A, B = np.array([c[0] for c in combos], float), np.array([c[1] for c in combos], float); H = np.array([c[2] for c in combos])
    n = len(combos); Q, V, T = np.tile(np.asarray(q, float), (n, 1)), np.tile(np.asarray(v, float), (n, 1)), np.tile(np.asarray(told, float), (n, 1)); first = T.copy()
    low, wall = np.full(n, np.inf), np.full(n, np.inf); up = np.array([.8, .8, 2.]) * DT
    for k in range(int(seconds / DT)):
        t = k * DT
        want = first if t < delay else np.where((t - delay < H)[:, None], A, B)
        frm = np.where(T * want < 0, 0, T); T = np.where(np.abs(want) > np.abs(frm), frm + np.clip(want - frm, -up, up), want)
        aim = T * np.where(np.arange(3) == 0, np.where(T[:, :1] > 0, 0.98, 0.90), GAIN)
        V = V + np.clip((aim - V) * (1 - np.exp(-DT / TAU)), -ACC * DT, ACC * DT)
        c, s = np.cos(Q[:, 2]), np.sin(Q[:, 2]); Q = Q + DT * np.column_stack([c * V[:, 0] - s * V[:, 1], s * V[:, 0] + c * V[:, 1], V[:, 2]])
        c, s = np.cos(Q[:, 2:3]), np.sin(Q[:, 2:3]); x, y = Q[:, :1] + c * D[:, 0] - s * D[:, 1], Q[:, 1:2] + s * D[:, 0] + c * D[:, 1]
        for p in men(t + DT): low = np.minimum(low, (np.hypot(x - p[0], y - p[1]) - D[:, 2]).min(1) - 0.22)
        if k % 10 == 9:
            for x0, y0, x1, y1 in world: wall = np.minimum(wall, (np.hypot(np.maximum(np.maximum(x0 - x, x - x1), 0), np.maximum(np.maximum(y0 - y, y - y1), 0)) - D[:, 2]).min(1))
    ok = np.where(wall > 0.05, low, -9); i = int(np.argmax(ok)); return round(float(ok[i]), 2), combos[i]
def solids(w):
    out = []
    for o in w.items:
        if o.label == "floor": continue
        r = (o.size[0], o.size[1]) if o.shape == "box" else (2 * o.size[0], 2 * o.size[0])
        out.append((o.center[0] - r[0] / 2, o.center[1] - r[1] / 2, o.center[0] + r[0] / 2, o.center[1] + r[1] / 2))
    return out
def possible(k, starts, trace=None, seconds=8.0):
    w, a = S[k](); tr = []
    r = run(w, trace=tr, **a) if trace is None else trace
    ts = np.array([c["t"] for c in tr]); out = []
    # the men never react in these scenarios: play them again without a robot
    m, _ = S[k](); P = []
    for n in range(1, int((max(starts) + seconds + 1) / DT)):
        for x in m.walkers: x.advance(DT, n * DT, np.array([99., 99.]))
        P.append([x.p.copy() for x in m.walkers])
    P = np.array(P)
    for t0 in starts:
        c = tr[int(np.argmin(np.abs(ts - t0)))]; n0 = int(round(c["t"] / DT))
        g, how = plan(c["q"], c["v"], c["rel"], lambda t: P[min(n0 + int(round(t / DT)) - 1, len(P) - 1)], solids(w), seconds)
        seen = [f"{i}{'w' if wk else '-'}" for i, p, v, ra, h, wk in c["tracks"]]
        out.append((round(c["t"], 1), g, how, seen))
    return r, out
if __name__ == "__main__":
    r, out = possible(sys.argv[1], [float(x) for x in sys.argv[2].split(",")]); show(sys.argv[1], r)
    for t, g, how, seen in out: print(f"   from t={t:4.1f} (tracks known {seen}) best possible smallest gap {g:5.2f} m with {how[0]} for {how[2]} s, then {how[1]}")
