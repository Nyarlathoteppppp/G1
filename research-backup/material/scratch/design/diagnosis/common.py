"""Shared helpers: geometry of the robot, recordings, response models."""
import pickle
import numpy as np

PED = "/tmp/claude-0/s/952302915169/scratchpad/ped/"
DISCS = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])
RUNS = {1009: (8.14, 0), 1014: (23.02, 0), 1031: (20.80, 2), 1033: (24.023, 0), 1036: (24.657, 0), 1038: (20.445, 2)}


def load(seed):
    return pickle.load(open(PED + f"c_{seed}.pkl", "rb"))


def hull_gap(q, p, r=0.22):
    """Distance of the hull of the robot (pose q = x y yaw, any leading shape) to a disc at p."""
    q, p = np.asarray(q, float), np.asarray(p, float)
    c, s = np.cos(q[..., 2]), np.sin(q[..., 2])
    best = np.full(np.broadcast(q[..., 0], p[..., 0]).shape, np.inf)
    for x, y, rr in DISCS:
        dx = q[..., 0] + c * x - s * y - p[..., 0]
        dy = q[..., 1] + s * x + c * y - p[..., 1]
        best = np.minimum(best, np.hypot(dx, dy) - rr - r)
    return best


def people(d):
    """Times and true positions (n, walkers, 2) of a recording."""
    t = np.array([c["t"] for c in d["calls"]])
    return t, np.array([[w[0] for w in c["walkers"]] for c in d["calls"]])
