"""Replays a recorded run into CameraTracker and prints what it says. Scratch only."""
import argparse, json, pickle, time, zlib
from collections import deque
import numpy as np
from realtime import _core
from realtime.calibration.online import CameraTracker, OnlineConfig, TrackerConfig
from realtime.calibration.pairs import PairCalibrator, PairConfig, thin
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.geometry import transform, inv
from realtime.runtime.messages import PoseHistory, ScanPacket
from realtime.sensors.camera_file import named_camera

ap = argparse.ArgumentParser()
ap.add_argument("file"); ap.add_argument("--error", type=float, nargs=3, default=(0, 0, 0)); ap.add_argument("--every", type=int, default=10)
ap.add_argument("--stop", type=float, default=1e9); ap.add_argument("--after", type=float, default=1.0); ap.add_argument("--move", type=float, default=0.0)
ap.add_argument("--py", type=float, default=0.04, help="prior sigma of trans_y"); ap.add_argument("--axis", type=float, nargs=8)
ap.add_argument("--knock", type=float, nargs=4)
ap.add_argument("--cloud", default="full"); ap.add_argument("--around", type=float, default=1.0); ap.add_argument("--leaf", type=float, default=0.03); ap.add_argument("--skip", type=int, default=1)
ap.add_argument("--fix", action="store_true"); ap.add_argument("--prior", type=float, nargs=8); ap.add_argument("--quiet", action="store_true"); ap.add_argument("--start", type=float, default=0.0); ap.add_argument("--period", type=float, default=0.5)
a = ap.parse_args()
f = open(a.file, "rb")
events = []
while True:
    try: events.append(pickle.load(f))
    except EOFError: break
end = events[-1][1]
cam = named_camera(end["camera"], end["size"])
truth = CameraCalibration.of(cam)
if end["error"]:
    truth = truth.plus(injection(*end["error"][:3]))
d = injection(*a.error) if a.axis is None else np.array(a.axis) / DISPLAY_UNITS
start = truth.plus(-d)
poses, scans = PoseHistory(30.0), deque()
cfg = OnlineConfig()
if a.py != 0.04:
    p = list(cfg.prior_sigma); p[4] = a.py; cfg.prior_sigma = tuple(p)
if a.fix:
    from realtime.config import g1
    cfg.fixed = (0, 0, 0, *(start.T_imu_cam[:3, :3].T @ inv(g1.T_BODY_IMU)[:3, 2]), 0, 0)
tr = CameraTracker(PairCalibrator(start.apply(cam), poses), start, cfg, TrackerConfig(period=a.period))
if a.prior: tr.filter.prior = np.array(a.prior); tr.filter.cfg.prior_sigma = tuple(a.prior)
wait, last, n, ms, rows, prep = deque(), None, 0, [], [], []
np.set_printoptions(precision=2, suppress=True, linewidth=200)
for e in events:
    if e[0] == "packet":
        p = ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8))
        poses.add(p.trajectory)
        pts = np.delete(p.points, p.moving, 0) if len(p.moving) else p.points
        scans.append((p.t, transform(p.T_odom_imu, pts).astype(np.float32), p.trusted))
        while scans[0][0] < p.t - 3.5: scans.popleft()
        while wait and wait[0][0] + a.after <= p.t:
            t, im = wait.popleft()
            if not tr.wants(t): continue
            s = poses.state_at(t)
            if s is None: continue
            if a.move and last is not None:
                D = inv(last) @ s[0]
                if np.linalg.norm(D[:3, 3]) < a.move and np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)) < a.move / 2: continue
            last = s[0]
            w = time.perf_counter()
            parts = [q for u, q, _ in scans if abs(u - t) < a.around][::a.skip]
            c = np.concatenate(parts)
            if a.cloud != "full":
                T = s[0] @ tr.filter.x.T_imu_cam
                q = (c - T[:3, 3].astype(np.float32)) @ T[:3, :3].astype(np.float32)
                z = q[:, 2]
                tx, ty = 1.15 * 0.5 * cam.width / cam.K[0, 0], 1.15 * 0.5 * cam.height / cam.K[1, 1]
                c = c[(z > 0.3) & (z < 10.5) & (np.abs(q[:, 0]) < tx * z) & (np.abs(q[:, 1]) < ty * z)]
            if a.leaf: c = thin(c, a.leaf)
            prep.append(1e3 * (time.perf_counter() - w))
            w = time.perf_counter()
            r = tr.offer(im, t, c)
            ms.append(1e3 * (time.perf_counter() - w))
            n += 1
            dev = r.calibration.minus(start) * DISPLAY_UNITS
            err = r.calibration.minus(truth) * DISPLAY_UNITS
            rows.append((t, dev, err, r.sigma * DISPLAY_UNITS, r.health.value))
            if n % a.every == 0 and not a.quiet:
                print(f"{t:6.1f} L{tr.level} {r.health.value:10s} g{r.groups:3d} rej{r.rejected:3d} err {err[:7]} sig {(r.sigma * DISPLAY_UNITS)[:7]} unobs {len(r.unobservable)} v={np.linalg.norm(s[1]):.2f} {len(c)} mis {np.median(tr._mismatch) if tr._mismatch else 0:.2f} {tr.changes} {r.reasons[:3]}", flush=True)
    elif e[0] == "image" and a.start < e[1] < a.stop:
        wait.append((e[2], e[3]))
print("changes", tr.changes, "ms", np.percentile(ms, [50, 95, 100]).round(1), "n", n)

R = np.array([np.r_[r[0], np.linalg.norm(r[2][:3]), np.linalg.norm(r[2][3:6]), abs(r[2][4]), abs(r[2][6])] for r in rows])
def since(ok):
    bad = np.flatnonzero(~ok); k = 0 if not len(bad) else bad[-1] + 1
    return round(float(R[k, 0]), 1) if k < len(R) else None
h = [r[4] for r in rows]
print(f"{a.cloud} around {a.around} leaf {a.leaf} skip {a.skip}: rot<0.3 at {since(R[:,1]<0.3)} rot<0.15 at {since(R[:,1]<0.15)} time<3ms at {since(R[:,4]<3)} conv {next((r[0] for r in rows if r[4]=='converged'), None)}"
      f" conv share {np.mean([x=='converged' for x in h]):.2f} end rot {R[-10:,1].mean():.3f} trans {R[-10:,2].mean():.2f} y {R[-10:,3].mean():.2f} time {R[-10:,4].mean():.2f} | prep {np.median(prep):.0f} offer {np.median(ms):.0f} p95 {np.percentile(ms,95):.0f} points {len(c)}")
