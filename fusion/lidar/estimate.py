"""Offline, single-threaded IMU-aided point-to-plane scan matching."""

import importlib.metadata
import importlib.util
from pathlib import Path
import subprocess, sysconfig, tempfile
import time
import numpy as np
from scipy.spatial.transform import Rotation
from capture import align_up


def native(output):
    """Compile the supplied solver locally. No ROS node, driver or network is used."""
    import pybind11

    eigen = importlib.metadata.distribution("cmeel-eigen").locate_file("cmeel.prefix/include/eigen3")
    with tempfile.TemporaryDirectory(dir=output, prefix=".compile-") as scratch:
        library = Path(scratch) / ("surfel" + sysconfig.get_config_var("EXT_SUFFIX"))
        cmd = [
            "clang++",
            "-std=c++17",
            "-O3",
            "-DNDEBUG",
            "-DEIGEN_NO_DEBUG",
            "-fPIC",
            "-shared",
            "-I" + str(eigen),
            "-I" + pybind11.get_include(),
            "-I" + sysconfig.get_path("include"),
            str(Path(__file__).with_name("surfel.cpp")),
            "-o",
            str(library),
        ]
        if sysconfig.get_platform().startswith("macosx"):
            cmd += ["-undefined", "dynamic_lookup"]
        subprocess.run(cmd, check=True)
        spec = importlib.util.spec_from_file_location("surfel", library)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module


def floor_start(a, rng, height):
    # At the end the platform can be tilted. Estimate local up from the last floor.
    xyz, _ = a.compensate(-1, a.frame(-1), a.first_R)
    pts = xyz[(np.linalg.norm(xyz, axis=1) < 3.0) & (xyz[:, 2] > 0.55)]
    best = 0
    if len(pts) >= 3:
        for _ in range(300):
            A, B, D = pts[rng.choice(len(pts), 3, replace=False)]
            z = np.cross(B - A, D - A)
            if z[2] > 0:
                z = -z
            z /= np.linalg.norm(z) + 1e-9
            h = -A @ z
            if z[2] > -0.75 or abs(h - height) > 0.2:
                continue
            sel = np.abs(pts @ z + h) < 0.032
            if sel.sum() > best:
                best = sel.sum()
                patch = pts[sel]
    if best < 3:
        raise ValueError("末帧没有找到符合倒装方向和给定高度的地面，不能初始化反向扫描")
    up = np.linalg.eigh(np.cov(patch.T))[1][:, 0]
    if up[2] > 0:
        up = -up
    return align_up(up), float(-np.median(patch @ up)), int(best)


def solve(a, solver, height, npoints, vsize, flip=False):
    start = time.monotonic()
    n = len(a.ts)
    rng = np.random.default_rng(511)
    ref = solver.Map(vsize)
    rots = np.zeros((n, 3, 3))
    tr = np.zeros((n, 3))
    vels = np.zeros_like(tr)
    diag = np.zeros((n, 12))
    R, t, v = a.first_R, np.array([0.0, 0.0, float(height)]), np.zeros(3)
    floor_inliers = 0
    if flip:
        R, t[2], floor_inliers = floor_start(a, rng, height)
    seed_height = t[2]
    direction = "reverse" if flip else "forward"
    indices = range(n - 1, -1, -1) if flip else range(n)
    for k, i in enumerate(indices):
        frame = a.frame(i)
        d = np.einsum("ij,ij->i", frame["xyz"], frame["xyz"])
        usable = np.flatnonzero((d > 0.38**2) & (d < 19**2))
        if not len(usable):
            raise ValueError(f"第 {i} 扫描没有有效测距")
        s = rng.choice(usable, min(npoints, len(usable)), replace=False)
        if k:
            prev = indices[k - 1]
            dt = a.centers[i] - a.centers[prev]
            R, dv, dp = a.preintegrate(prev, i, R)
            R = Rotation.from_matrix(R).as_matrix()
            t = t + v * dt + dp
            v = v + dv
        prior = t.copy()
        predR = R.copy()
        xyz, tau = a.compensate(i, frame[s], R)
        if k:
            for it in range(6):
                q = xyz + tau[:, None] * (v @ R)
                step, m, g, err, H = ref.solve(
                    q, R, t, 0.25 if it < 2 else 0.194, (0.047, 0.031, 0.022)[min(it, 2)], 0.8
                )
                R = Rotation.from_rotvec(step[:3]).as_matrix() @ R
                t = t + step[3:]
                if np.linalg.norm(step[:3]) < 0.00015 and np.linalg.norm(step[3:]) < 0.0004:
                    break
            v = v + (t - prior) / dt * 0.72
            diag[i] = [
                len(s),
                m,
                g,
                err,
                np.linalg.norm(t - prior),
                Rotation.from_matrix(R @ predR.T).magnitude(),
                *H,
            ]
        else:
            use = a.compensate(i, frame[usable], R)[0]
            ref.add(use @ R.T + t)
        if k > 5 and g < len(s) * 0.25:
            raise ValueError(f"第 {i} 扫描配准丢失，方向 {direction}，4 cm 内 {g}/{len(s)}")
        # Reduce duplicate insertions during the measured static opening.
        if k < 10 or a.centers[i] > a.stationary_s - 2 or not k % 12:
            ref.add(xyz @ R.T + t + tau[:, None] * v)
        rots[i], tr[i], vels[i] = R, t, v
        if not k % 500:
            print(direction, k, "/", n, "elapsed_s", round(time.monotonic() - start, 1), flush=True)
    return dict(
        R=rots,
        t=tr,
        v=vels,
        times=a.centers,
        diag=diag,
        initial_height_m=seed_height,
        initial_floor_points=floor_inliers,
    )


def combine(a, b, from_s):
    # Same scan index in each direction. The moving portion constrains relative yaw.
    x, y = a["t"], b["t"]
    use = a["times"] >= from_s
    if use.sum() < 3:
        raise ValueError("双向轨迹配准起始时间过晚，需保留至少三个对应姿态")
    xp, yp = x[use].mean(0), y[use].mean(0)
    rr = Rotation.align_vectors(x[use] - xp, y[use] - yp)[0]
    z = rr.apply(y - yp) + xp
    dr = Rotation.from_matrix((rr.as_matrix() @ b["R"]) @ a["R"].transpose(0, 2, 1))
    R = Rotation.from_rotvec(0.5 * dr.as_rotvec()).as_matrix() @ a["R"]
    return dict(
        R=R,
        t=0.5 * (x + z),
        v=0.5 * (a["v"] + rr.apply(b["v"])),
        times=a["times"],
        pos_diff=np.linalg.norm(z - x, axis=1),
        ang_diff=dr.magnitude() * 180 / np.pi,
    )


def aggregate(flight, solver, data, voxel, min_scans):
    grid = solver.Aggregate(voxel)
    used = np.zeros(len(data["t"]), np.int64)
    start = time.monotonic()
    for i, (R, t, v) in enumerate(zip(data["R"], data["t"], data["v"])):
        p = flight.frame(i)
        r2 = np.einsum("ij,ij->i", p["xyz"], p["xyz"])
        p = p[(r2 > 0.38**2) & (r2 < 22**2)]
        xyz, tau = flight.compensate(i, p, R)
        xyz = xyz @ R.T + t + tau[:, None] * v
        keep = (xyz[:, 2] > -0.18) & (xyz[:, 2] < 3.5)
        grid.add(np.column_stack([xyz[keep], p["intensity"][keep]]), i)
        used[i] = keep.sum()
        if not i % 500:
            print(
                "accumulate",
                i,
                "/",
                len(used),
                "elapsed_s",
                round(time.monotonic() - start, 1),
                flush=True,
            )
    raw = grid.get()
    del grid
    return raw[raw[:, 5] >= min_scans], used, len(raw)
