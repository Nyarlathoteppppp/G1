import glob, pickle
import numpy as np
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"
D = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])
def disc_gap(q, p, r=0.22):
    c, s = np.cos(q[:, 2]), np.sin(q[:, 2]); best = np.full(len(q), np.inf)
    for x, y, rr in D:
        best = np.minimum(best, np.hypot(q[:, 0] + c * x - s * y - p[:, 0], q[:, 1] + s * x + c * y - p[:, 1]) - rr - r)
    return best
class Run: pass
def full(path):
    d = pickle.load(open(path, "rb")); C = d["calls"]; o = Run(); o.seed, o.d, o.result = d["seed"], d, d["result"]
    o.t = np.array([c["t"] for c in C]); o.q = np.array([c["true"] for c in C]); o.v = np.array([c["vtrue"] for c in C]); o.cmd = np.array([c["cmd"] for c in C])
    o.limit = np.array([c["limit"] for c in C]); o.mode = [c["mode"] for c in C]; o.note = [c["note"] for c in C]; o.free = np.array([c["free"] for c in C]); o.exec = np.array([c["exec"] for c in C])
    o.P = np.array([[w[0] for w in c["walkers"]] for c in C]); o.V = np.array([[w[1] for w in c["walkers"]] for c in C])
    o.contacts = [(c["t"], int(c["what"][-1])) for c in d["result"]["collisions"] if c["what"].startswith("walker")]
    o.g = np.stack([disc_gap(o.q, o.P[:, j]) for j in range(o.P.shape[1])], 1)
    return o
def bench(res):
    out = []
    for s, d in res.items():
        o = Run(); o.seed, o.d, o.result = s, d, d["r"]; tr = d["tr"]
        o.t, o.q, o.v, o.cmd, o.limit, o.P, o.V, o.mode, o.note = tr[:, 0], tr[:, 1:4], tr[:, 4:7], tr[:, 7:10], tr[:, 10], d["P"], d["V"], d["mode"], d["note"]
        o.free = o.t > 6.17; o.contacts = [(c["t"], c["who"]) for c in d["r"]["contacts"]]
        o.g = np.stack([disc_gap(o.q, o.P[:, j]) for j in range(o.P.shape[1])], 1); out.append(o)
    return out
def passes(o, reach=1.5, rel=6.2):
    """Every time a walker who does not give way gets level with the robot: (time, who, offset from the line, smallest gap of the discs around it, speed of the robot, speed of the command)."""
    out = []
    for j in (0, 2):
        if o.P.shape[1] < 3: continue
        u = o.V[:, j] / np.maximum(np.linalg.norm(o.V[:, j], axis=1), 1e-6)[:, None]
        rel_ = o.q[:, :2] - o.P[:, j]; along = (rel_ * u).sum(1); off = np.abs(rel_[:, 0])
        for i in range(1, len(o.t)):
            if o.t[i] < rel or not (along[i - 1] > 0 >= along[i]) or (u[i] @ u[i - 1]) < 0 or np.linalg.norm(rel_[i]) > reach: continue
            a, b = max(0, i - 12), min(len(o.t), i + 12)
            out.append((o.t[i], j, off[i], o.g[a:b, j].min(), np.hypot(*o.v[i, :2]), np.hypot(*o.cmd[i, :2]), i))
    return out
# Distance from the pelvis at which a cylinder of radius 0.22 m touches the collision meshes of the MuJoCo robot, every 15 degrees from straight ahead to the left (shape.py, medians over the step cycle).
STANDING = np.array([.565, .610, .595, .530, .455, .410, .398, .385, .370, .345, .318, .290, .280, .290, .305, .335, .365, .390, .400, .415, .455, .530, .595, .610])
FORWARD = np.array([.560, .605, .590, .528, .453, .410, .398, .388, .380, .375, .355, .338, .348, .330, .325, .340, .380, .393, .403, .413, .455, .530, .595, .605])
def body_gap(q, p, v=None):
    """Distance between person and robot minus the distance at which they touch, in the direction of the person."""
    d = p - q[:, :2]; a = np.arctan2(d[:, 1], d[:, 0]) - q[:, 2]; k = np.degrees(a) % 360 / 15
    i = np.floor(k).astype(int) % 24; f = k - np.floor(k)
    r = lambda T: T[i] * (1 - f) + T[(i + 1) % 24] * f
    w = 0.0 if v is None else np.clip(np.abs(v[:, 0]) / 0.5, 0, 1)
    return np.hypot(*d.T) - ((1 - w) * r(STANDING) + w * r(FORWARD))
def events(o, reach=1.3, rel=6.2):
    """Passes, and contacts after which the run ended or the walker never got level."""
    P = passes(o, reach, rel)
    for t, w in o.contacts:
        if w in (0, 2) and t > rel and not any(p[1] == w and abs(p[0] - t) < 1.0 for p in P):
            i = min(np.searchsorted(o.t, t), len(o.t) - 1); u = o.V[i, w] / max(np.linalg.norm(o.V[i, w]), 1e-6); rel_ = o.q[i, :2] - o.P[i, w]
            P.append((o.t[i], w, abs(rel_[0]), o.g[max(0, i - 12):i + 1, w].min(), np.hypot(*o.v[i, :2]), np.hypot(*o.cmd[i, :2]), i))
    return P
