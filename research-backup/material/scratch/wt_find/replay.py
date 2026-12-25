"""Helpers for offline looks at a recording of rec.py."""
import pickle, sys, zlib
from types import SimpleNamespace
import numpy as np
from realtime import _core
from realtime.geometry import inv, transform, wrap, yaw_of
from realtime.mapping.global_grid import fill_pinholes

DISCS = [(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)]

def load(path):
    d = pickle.load(open(path, "rb"))
    return d, d["rec"]

def view(r):
    v = r["local"]
    s = np.frombuffer(zlib.decompress(v["state"]), np.uint8).reshape(v["shape"])
    e = np.frombuffer(zlib.decompress(v["esdf"]), np.float32).reshape(v["shape"])
    return SimpleNamespace(state=s, esdf=e, grid_origin=v["origin"], cell=v["cell"], t=v["t"])

def sample(f, v, p):
    x = (p[..., 0] - v.grid_origin[0]) / v.cell - 0.5; y = (p[..., 1] - v.grid_origin[1]) / v.cell - 0.5
    xi, yi = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - xi, y - yi
    return (f[yi, xi] * (1 - fx) + f[yi, xi + 1] * fx) * (1 - fy) + (f[yi + 1, xi] * (1 - fx) + f[yi + 1, xi + 1] * fx) * fy

def clearance(v, x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return min(float(sample(v.esdf, v, np.array([x + c * a - s * b, y + s * a + c * b]))) - r for a, b, r in DISCS)

def odom_to_world(r):
    """T_world_odom as (R, t, yaw)"""
    T = r["T_true_map"] @ r["T_map_odom"]
    return T
def world_to_odom(r, x, y, yaw=0.0):
    T = inv(odom_to_world(r)); p = transform(T, np.array([[x, y, 0.0]]))[0, :2]
    return p[0], p[1], yaw + yaw_of(T)
