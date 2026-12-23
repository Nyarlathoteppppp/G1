"""Refine prealigned cameras by sparse, coupled, per-frame Sim(3) corrections."""

import argparse
from pathlib import Path

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

# Voxel side (m), first and last robust scale (m), iterations, samples per frame.
LEVELS = ((0.085, 0.180, 0.105, 14, 80), (0.048, 0.100, 0.052, 15, 120))


def cross(x):
    S = np.zeros(x.shape + (3,), dtype=x.dtype)
    S[:, 0, 1] = -x[:, 2]
    S[:, 0, 2] = x[:, 1]
    S[:, 1, 0] = x[:, 2]
    S[:, 1, 2] = -x[:, 0]
    S[:, 2, 0] = -x[:, 1]
    S[:, 2, 1] = x[:, 0]
    return S


def rot(x):
    return Rotation.from_rotvec(x).as_matrix()


def apply(R, p):
    return np.einsum("nij,nj->ni", R, p)


def key(x):
    return (x[:, 0] * 1048576 + x[:, 1]) * 1048576 + x[:, 2]


def voxels(x, v):
    """Voxel means in the chosen metric frame."""
    idx = key(np.floor(x / v).astype("int64"))
    _, ind = np.unique(idx, return_inverse=True)
    ct = np.bincount(ind)
    return np.column_stack([np.bincount(ind, weights=c) / ct for c in x.T])


def train_scan(x, v):
    """Build weighted local surface normals from the training returns only."""
    p = voxels(x, v)
    if len(p) < 14:
        raise ValueError("训练点云不足 14 个体素，无法估计 14 邻域法向")
    kd = cKDTree(p)
    normal = []
    plan = []
    for begin in range(0, len(p), 32000):
        part = p[begin : begin + 32000]
        d, j = kd.query(part, k=14, workers=1)
        pts = p[j]
        w = (1 / (1 + (d / (2 * v)) ** 4))[:, :, None]
        qt = pts - np.sum(w * pts, axis=1, keepdims=True) / w.sum(axis=1, keepdims=True)
        val, V = np.linalg.eigh(np.swapaxes(qt, 1, 2) @ (qt * w))
        normal.append(V[:, :, 0])
        plan.append(
            np.clip((val[:, 1] - val[:, 0]) / np.maximum(val[:, 2], 1.0e-8), 0, 1)
            / (1 + (d[:, -1] / (5 * v)) ** 4)
        )
    return p, np.concatenate(normal), np.concatenate(plan), kd


def select(data, fit_frames, n):
    """Choose a reproducible subset independently in each source frame."""
    i = data[:, -1].astype(int)
    keep = fit_frames[i] & (data[:, 7] < 9) & (data[:, 6] > 3.2) & (data[:, 2] > -0.30) & (data[:, 2] < 3.0)
    # Confidence and incidence drive reliability. Sparse floors alone cannot fix XY.
    w = np.minimum(data[:, 6] / 7.5, 1) * np.clip(np.abs(data[:, 10]) / 0.65, 0.15, 1)
    w *= np.minimum(1, 4 / np.maximum(0.6, data[:, 7]))
    floorlike = (np.abs(data[:, 5]) > 0.85) & ((data[:, 2] < 0.22) | (data[:, 2] > 2.3))
    w[floorlike] *= 0.35
    rng = np.random.default_rng(230637)
    indices = []
    # The source generator emits at most 1,300 contiguous rows per frame.
    starts = np.flatnonzero(np.diff(i)) + 1
    for a, b in zip(np.r_[0, starts], np.r_[starts, len(i)]):
        idx = np.flatnonzero(keep[a:b]) + a
        indices.append(np.sort(rng.choice(idx, min(n, len(idx)), replace=False)))
    k = np.concatenate(indices)
    return i[k], data[k, :3].astype(float), data[k, 3:6].astype(float), w[k].astype(float)


def normal_eq(N, k, J, r, w):
    """Aggregate single-frame pose blocks without materializing a dense design matrix."""
    B = np.zeros((N, 7, 7))
    b = np.zeros((N, 7))
    for u in range(7):
        wj = J[:, u] * w
        b[:, u] = np.bincount(k, weights=wj * r, minlength=N)
        for v in range(u, 7):
            B[:, u, v] = B[:, v, u] = np.bincount(k, weights=wj * J[:, v], minlength=N)
    return B, b


def correct(points, idx, centres, state):
    """Apply the correction around the original optical centre of each observation."""
    delta, R, ls = state
    return centres[idx] + delta[idx] + apply(R[idx], points - centres[idx]) * np.exp(ls[idx, None])


def prior_edges(poses, temporal, matches, seams=()):
    """Indices are zero-based. A match carries an inlier count, not a relative pose."""
    P0, R0 = poses[:, :3, 3], poses[:, :3, :3]
    reg = np.asarray(temporal, dtype=int).reshape(-1, 2)
    e = np.asarray(matches, dtype=int).reshape(-1, 3)
    reach = np.abs(e[:, 1] - e[:, 0])
    e = e[(reach > 7) & (e[:, 2] >= 12)]
    i, j = np.vstack((reg, e[:, :2])).T
    if not len(i):
        return i, j, np.empty(0)
    change = np.linalg.norm(P0[i] - P0[j], axis=1)
    angle = Rotation.from_matrix(R0[i] @ R0[j].transpose(0, 2, 1)).magnitude()
    confidence = 1 / (1 + change / 0.10 + angle / 0.16)
    confidence[np.isin(j, seams)] *= 0.45
    confidence[len(reg) :] *= np.clip(e[:, 2] / 36, 0, 1) * np.minimum(0.08, 1 / np.abs(e[:, 0] - e[:, 1]))
    return i, j, confidence


def priors(P0, state, edges):
    """Keep adjacent corrections coherent at the midpoint of each camera pair."""
    N = len(P0)
    dp, R, logsc = state
    i, j, w = edges
    mid = 0.5 * (P0[i] + P0[j])

    def evaluate(k):
        x = apply(R[k], mid - P0[k]) * np.exp(logsc[k, None])
        u = np.tile(np.eye(7), (len(x), 1, 1))
        u[:, :3, 3:6] = -cross(x)
        u[:, :3, 6] = x
        return x + P0[k] + dp[k], u

    a, U = evaluate(i)
    b, V = evaluate(j)
    err = np.column_stack(
        [a - b, Rotation.from_matrix(R[i] @ R[j].transpose(0, 2, 1)).as_rotvec(), logsc[i] - logsc[j]]
    )
    W = w[:, None] * np.array([3200, 3200, 4000, 26000, 26000, 12500, 5500])[None]
    H = np.zeros((N, 7, 7))
    g = np.zeros((N, 7))
    for q, X, sgn in ((i, U, 1), (j, V, -1)):
        np.add.at(H, q, X.transpose(0, 2, 1) @ (W[:, :, None] * X))
        np.add.at(g, q, np.einsum("nji,nj->ni", X, sgn * W * err))
    ij = -(U.transpose(0, 2, 1) @ (W[:, :, None] * V))
    # Weak zero-mean restraint on camera axes and local depth scales.
    weight = np.array([0.014, 0.014, 0.18, 5.0, 5.0, 0.55, 1.4])
    H += np.diag(weight)[None]
    g += np.column_stack((dp, Rotation.from_matrix(R).as_rotvec(), logsc)) * weight[None, :]
    return H, g, ij


def tie(P0, state, anchors, weight):
    """Soft constraints keep already aligned metric reference points stationary."""
    i, Q = anchors[:, 0].astype(int), anchors[:, 1:]
    dp, R, ls = state
    x = apply(R[i], Q - P0[i]) * np.exp(ls[i, None])
    r = x + P0[i] + dp[i] - Q
    J = np.concatenate((np.tile(np.eye(3), (len(i), 1, 1)), -cross(x), x[:, :, None]), axis=2)
    return normal_eq(len(P0), np.repeat(i, 3), J.reshape(-1, 7), r.ravel(), weight)


def data_term(P0, state, surf, obs, sigma, pt_weight=0.04):
    """Robust point-to-plane residuals plus a weak point-to-point term."""
    p, normal, plan, kd = surf
    i, xyz, n0, c = obs
    dp, R, ls = state
    rel = apply(R[i], xyz - P0[i]) * np.exp(ls[i, None])
    q = rel + P0[i] + dp[i]
    # Gating is on measured spatial support, not just the plane residual.
    d, idx = kd.query(q, distance_upper_bound=sigma * 3.6, k=1, workers=1)
    ok = np.isfinite(d)
    k = i[ok]
    lid = idx[ok]
    norm = normal[lid]
    dot = np.sum(norm * apply(R[k], n0[ok]), axis=1)
    sim = np.clip((np.abs(dot) - 0.52) / 0.43, 0, 1)
    w = sim * c[ok] * (0.2 + np.minimum(1, plan[lid] * 1.8))
    vec = q[ok] - p[lid]
    r = (norm * vec).sum(1)
    w /= 1 + (r / sigma) ** 2 + 0.18 * (d[ok] / sigma) ** 2
    w *= 1 / (1 + (d[ok] / (2.9 * sigma)) ** 8)
    v = rel[ok]
    J = np.column_stack((norm, np.cross(v, norm), np.sum(norm * v, axis=1)))
    H, g = normal_eq(len(P0), k, J, r, w)
    if pt_weight:
        for axis in np.eye(3):
            J = np.column_stack((np.tile(axis, (len(k), 1)), np.cross(v, axis), v @ axis))
            h, b = normal_eq(len(P0), k, J, vec @ axis, w * pt_weight)
            H += h
            g += b
    if not np.any(w > 0):
        raise ValueError("没有正权重的点面对应，请检查初配准、法向和拟合范围")
    return H, g, np.count_nonzero(w > 0.1), np.average(np.abs(r), weights=w)


def refine(
    poses_c2w,
    scan,
    samples,
    fit_frames,
    temporal,
    matches,
    seams,
    anchors,
    initial,
    *,
    clip_records=None,
    levels=LEVELS,
    verbose=False,
):
    """Use metric coordinates throughout. Return corrections and poses, never robot commands."""
    P0 = poses_c2w[:, :3, 3]
    N = len(poses_c2w)
    edges = prior_edges(poses_c2w, temporal, matches, seams)
    state = (
        np.column_stack((initial[:, :2], np.zeros(N))),
        Rotation.from_euler("z", np.deg2rad(initial[:, 2:3])).as_matrix(),
        np.log(initial[:, 3]),
    )
    i, j, _ = edges
    rows = np.hstack((np.arange(N), i, j))
    cols = np.hstack((np.arange(N), j, i))
    row = np.repeat(np.ravel(rows[:, None] * 7 + np.arange(7)), 7)
    col = np.tile(cols[:, None] * 7 + np.arange(7), (1, 7)).ravel()
    for voxel, si, sf, steps, ns in levels:
        obs = select(samples, fit_frames, ns)
        surf = train_scan(scan, voxel)
        if verbose:
            print("obs", ns, len(obs[0]), "laser", len(surf[0]), "voxel", voxel, flush=True)
        for iteration, sigma in enumerate(np.geomspace(si, sf, steps)):
            H, g, count, err = data_term(P0, state, surf, obs, sigma, pt_weight=0.04)
            h, b, ij = priors(P0, state, edges)
            H += h
            g += b
            if len(anchors):
                a, t = tie(P0, state, anchors, 160)
                H += a
                g += t
            mats = np.concatenate((H, ij, ij.transpose(0, 2, 1)))
            lhs = sparse.coo_matrix((mats.ravel(), (row, col)), shape=(N * 7, N * 7)).tocsc()
            upd = -spsolve(lhs, g.ravel(), permc_spec="NATURAL").reshape(N, 7)
            dp, R, ls = state
            state = (dp + upd[:, :3], rot(upd[:, 3:6]) @ R, ls + upd[:, 6])
            if verbose and iteration in (0, steps - 1):
                print(
                    f"iteration {iteration + 1}, sigma {sigma:.3f} m, weighted matches {count}, mean absolute plane residual {err:.5f} m"
                )
        del surf
    dp, R, ls = state
    refined = poses_c2w.astype(float, copy=True)
    refined[:, :3, :3] = R @ poses_c2w[:, :3, :3]
    refined[:, :3, 3] = P0 + dp
    result = dict(poses_c2w=refined, depth_scale=np.exp(ls), dp=dp, R=R, ls=ls, fit_frames=fit_frames)
    if clip_records is not None:
        result["clip_records"] = clip_records
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("problem", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with np.load(args.problem, allow_pickle=False) as problem:
        result = refine(**problem, verbose=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("xb") as stream:
        np.savez(stream, **result)
    print(f"{len(result['poses_c2w'])} 帧，输出 {args.out}")


if __name__ == "__main__":
    main()
