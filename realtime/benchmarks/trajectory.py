"""Trajectory accuracy against point ground truth (total station) or full poses."""
from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp


def interpolate_poses(t: np.ndarray, T: np.ndarray, q: np.ndarray) -> np.ndarray:
    r = Slerp(t, Rotation.from_matrix(T[:, :3, :3]))(q).as_matrix()
    p = np.column_stack([np.interp(q, t, T[:, k, 3]) for k in range(3)])
    out = np.tile(np.eye(4), (len(q), 1, 1))
    out[:, :3, :3], out[:, :3, 3] = r, p
    return out


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rigid transform (no scale) with dst ~ R @ src + t."""
    a, b = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - b).T @ (src - a))
    d = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    r = u @ d @ vt
    return r, b - r @ a


def prism_error(t: np.ndarray, T_world_imu: np.ndarray, tq: np.ndarray, prism: np.ndarray,
                lever: np.ndarray | None = None, max_gap: float = 0.25, fit_time: bool = True) -> dict:
    """ATE and drift against a total-station track.

    The prism offset from the IMU is not part of the public calibration, so it is estimated together
    with the rigid alignment unless `lever` is given. With thousands of positions and only three extra
    unknowns this hides at most the constant part of the error.
    """
    # Epoch seconds only resolve 0.2 us, too coarse for the numeric derivative with respect to time.
    epoch = float(t[0])
    t, tq = np.asarray(t) - epoch, np.asarray(tq) - epoch
    ok = (tq > t[0] + 0.1) & (tq < t[-1] - 0.1)
    k = np.clip(np.searchsorted(t, tq), 1, len(t) - 1)
    ok &= (t[k] - t[k - 1]) < max_gap
    tq, prism = tq[ok], prism[ok]

    def predict(x, tt):
        T = interpolate_poses(t, T_world_imu, np.clip(tt, t[0], t[-1]))
        return T[:, :3, 3] + np.einsum("nij,j->ni", T[:, :3, :3], x)

    l0 = np.zeros(3) if lever is None else np.asarray(lever, float)
    r0, p0 = umeyama(predict(l0, tq), prism)
    x0 = np.r_[Rotation.from_matrix(r0).as_rotvec(), p0, l0, 0.0]
    free = np.r_[np.ones(6), np.ones(3) if lever is None else np.zeros(3), 1.0 if fit_time else 0.0].astype(bool)

    def residual(y):
        x = x0.copy()
        x[free] = y
        q = predict(x[6:9], tq + x[9])
        return (Rotation.from_rotvec(x[:3]).apply(q) + x[3:6] - prism).ravel()

    sol = least_squares(residual, x0[free], loss="soft_l1", f_scale=0.1, x_scale="jac")
    x = x0.copy()
    x[free] = sol.x
    est = Rotation.from_rotvec(x[:3]).apply(predict(x[6:9], tq + x[9])) + x[3:6]
    e = np.linalg.norm(est - prism, axis=1)
    path = np.linalg.norm(np.diff(prism, axis=0), axis=1).sum()

    # Relative error: displacement over fixed distances, aligned only by the global rotation.
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(prism, axis=0), axis=1))]
    rel = {}
    for d in (5.0, 10.0, 20.0):
        j = np.searchsorted(s, s + d)
        m = j < len(s)
        if m.sum() > 10:
            i = np.nonzero(m)[0]
            de = (est[j[m]] - est[i]) - (prism[j[m]] - prism[i])
            rel[f"rte_{d:.0f}m"] = float(np.sqrt((de ** 2).sum(1).mean()))
    return {"n": int(len(e)), "path_m": float(path), "ate_rmse": float(np.sqrt((e ** 2).mean())),
            "ate_median": float(np.median(e)), "ate_p95": float(np.percentile(e, 95)), "ate_max": float(e.max()),
            "lever": x[6:9].tolist(), "time_offset": float(x[9]), **rel,
            "_est": est, "_gt": prism, "_t": tq + epoch}
