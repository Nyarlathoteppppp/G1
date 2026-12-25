"""Finite-difference check of multiclip/solve.py normal equations (point-plane, tie, priors)."""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.spatial.transform import Rotation
from multiclip import solve as S
rng = np.random.default_rng(0)
N = 5; P0 = rng.normal(0, 2, (N, 3)); R = Rotation.from_rotvec(rng.normal(0, .2, (N, 3))).as_matrix(); ls = rng.normal(0, .05, N); dp = rng.normal(0, .1, (N, 3))
state = (dp, R, ls)
def step(state, k, u, h):
    dp, R, ls = (a.copy() for a in state); e = np.zeros(7); e[u] = h
    dp[k] += e[:3]; R[k] = S.rot(e[None, 3:6])[0] @ R[k]; ls[k] += e[6]; return dp, R, ls
# tie: residual r = x + P0 + dp - Q
Q = rng.normal(0, 3, (20, 3)); idx = rng.integers(0, N, 20); anchors = np.c_[idx, Q]
def cost_tie(s):
    x = S.correct(Q, idx, P0, s) - Q; return .5 * 160 * np.sum(x**2)
_, g = S.tie(P0, state, anchors, 160)
num = np.array([[(cost_tie(step(state, k, u, 1e-6)) - cost_tie(step(state, k, u, -1e-6))) / 2e-6 for u in range(7)] for k in range(N)])
print("tie gradient max rel err", np.abs(num - g).max() / np.abs(num).max())
# priors
edges = (np.array([0, 1, 2, 3, 0]), np.array([1, 2, 3, 4, 3]), np.array([1, .5, .7, 1, .2]))
W = np.array([3200, 3200, 4000, 26000, 26000, 12500, 5500]); w0 = np.array([0.014, 0.014, 0.18, 5.0, 5.0, 0.55, 1.4])
def cost_pr(s):
    dp, R, ls = s; i, j, w = edges; mid = .5 * (P0[i] + P0[j])
    f = lambda k: S.apply(R[k], mid - P0[k]) * np.exp(ls[k, None]) + P0[k] + dp[k]
    e = np.c_[f(i) - f(j), Rotation.from_matrix(R[i] @ R[j].transpose(0, 2, 1)).as_rotvec(), ls[i] - ls[j]]
    return .5 * np.sum(w[:, None] * W * e**2) + .5 * np.sum(w0 * np.c_[dp, Rotation.from_matrix(R).as_rotvec(), ls]**2)
_, g, _ = S.priors(P0, state, edges)
num = np.array([[(cost_pr(step(state, k, u, 1e-6)) - cost_pr(step(state, k, u, -1e-6))) / 2e-6 for u in range(7)] for k in range(N)])
print("prior gradient max rel err", np.abs(num - g).max() / np.abs(num).max(), "(rotation block uses the small-angle Jacobian I, so a few % is expected at 0.2 rad)")
small = (dp*.1, Rotation.from_rotvec(rng.normal(0, .01, (N, 3))).as_matrix(), ls*.1)
_, g, _ = S.priors(P0, small, edges); num = np.array([[(cost_pr(step(small, k, u, 1e-6)) - cost_pr(step(small, k, u, -1e-6))) / 2e-6 for u in range(7)] for k in range(N)])
print("prior gradient max rel err at realistic 0.01 rad", np.abs(num - g).max() / np.abs(num).max())
# data term: fix correspondences, weights
surf_p = rng.normal(0, 1, (400, 3)); nrm = rng.normal(size=(400, 3)); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
v = rng.normal(0, 1, (400, 3)); k = rng.integers(0, N, 400)
rel = S.apply(R[k], v - P0[k]) * np.exp(ls[k, None]); r = np.sum(nrm * (rel + P0[k] + dp[k] - surf_p), 1)
J = np.column_stack((nrm, np.cross(rel, nrm), np.sum(nrm * rel, axis=1)))
def res(s): return np.sum(nrm * (S.correct(v, k, P0, s) - surf_p), 1)
num = np.stack([(res(tuple(np.stack(z) for z in zip(*[(a, b, c) for a, b, c in zip(*[q for q in (state[0] + np.eye(7)[u, :3]*1e-6, S.rot(np.tile(np.eye(7)[u, 3:6]*1e-6, (N, 1))) @ R, ls + np.eye(7)[u, 6]*1e-6)])]))) - r) / 1e-6 for u in range(7)], 1)
print("point-plane Jacobian max abs err", np.abs(num - J).max())
