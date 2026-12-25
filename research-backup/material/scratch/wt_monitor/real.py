"""The camera monitor on recorded real data (GrandTour, ANYmal, MID-360). Scratch only."""
import argparse, json, sys, time
from types import SimpleNamespace
import numpy as np
from realtime import _core
from realtime.benchmarks.calibration_grandtour import MovedCamera
from realtime.benchmarks.lio_grandtour import make_config
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.sensors.grandtour import GrandTourMission
import realtime.runtime.camera_monitor as cm
import sys; sys.path.append('/tmp/claude-0/s/952302915169/scratchpad/wt_monitor'); import contrast

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=150); ap.add_argument("--cameras", nargs="+", default=["hdr_front", "alphasense_front_center"])
ap.add_argument("--cases", nargs="+", default=["0", "+", "-", "small", "time", "knock"]); ap.add_argument("--from", dest="start", type=float, nargs="+", default=[20.0])
ap.add_argument("--free", action="store_true", help="estimate the height too"); ap.add_argument("--every", type=float, default=0); ap.add_argument("--length", type=float, default=1e9)
a = ap.parse_args()
np.set_printoptions(precision=2, suppress=True, linewidth=200)
mission = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
cfg = make_config(mission, []); cfg.history_seconds = 1e4
lio, imu, k, scans = _core.Lio(cfg), mission.imu(), 0, []
w = time.time()
for scan in mission.scans(0, int(a.seconds * 10) + 25):
    j = np.searchsorted(imu[:, 0], scan.t_end + 0.006); lio.add_imu_batch(imu[k:j]); k = j
    r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
    if r.just_levelled: scans.clear()
    if r.levelled: scans.append(SimpleNamespace(t=r.t, T_odom_imu=np.array(r.T_world_imu), points=np.array(lio.last_points_imu(), np.float32), moving=np.zeros(0, np.int32), trusted=True))
base = float(imu[0, 0])
print(f"odometry of {len(scans)} scans in {time.time() - w:.0f} s", flush=True)
if a.free:
    make0 = cm.make_tracker
    def free(cam, poses, up): return make0(cam, poses, 0 * up)
    cm.make_tracker = free
CASES = {"0": (np.zeros(8), None), "+": (injection(1, 2, 15), None), "-": (injection(-1, -2, -15), None), "small": (injection(0.5, 1, 0), None), "time": (injection(0, 0, 10), None),
         "knock": (np.zeros(8), injection(1, 2, 15)), "knock-": (np.zeros(8), injection(-1, -2, -15)), "knock2": (np.zeros(8), injection(2, 4, 30)), "half": (np.zeros(8), injection(0.5, 1, 5)), "big": (injection(2, 5, 40), None)}
for name in a.cameras:
    cam, stamps = mission.camera(name), mission.image_stamps(name)
    n_images = len(list((mission.root / "img" / name).glob("*.jpeg")))
    ref = CameraCalibration.of(cam)
    for start in a.start:
        for case in a.cases:
            d, knock = CASES[case]
            stop = min(start + a.length, a.seconds)
            at = base + 0.5 * (start + stop)
            poses = lio if knock is None else MovedCamera(lio, ref, at, knock)
            believed, said, now, rows, trace, tr = ref.plus(-d).apply(cam), [], [0.0], [], [], None
            m = CameraMonitor(poses, MonitorConfig(), tracker=cm.make_tracker, say=lambda s: said.append((round(now[0] - base, 1), s)))
            i = int(np.searchsorted(stamps, base + start))
            changes, shown = [], 0
            for p in scans:
                if not base + start <= p.t <= base + stop: continue
                now[0] = p.t
                while i < min(n_images, len(stamps)) and stamps[i] <= p.t:
                    t = float(stamps[i])
                    if not m._cameras or t - m._cameras[0].taken >= m.period: m.offer_image(0, believed, mission.image(name, i, cam).image, t)
                    i += 1
                m.on_scan(p)
                before = m._cameras[0].keyframes if m._cameras else 0
                m.step()
                if m._cameras and m._cameras[0].keyframes > before:
                    c = m._cameras[0]; s = c.status
                    truth = ref if knock is None or c.t < at else ref.plus(knock)
                    x = s.calibration.minus(truth) * DISPLAY_UNITS
                    dev = s.calibration.minus(CameraCalibration.of(believed)) * DISPLAY_UNITS
                    tr = c.tracker if c.tracker is not None else tr
                    trace.append([round(c.t - base, 2), tr.level, s.health.value, np.round(dev[:7], 3).tolist(), np.round((s.sigma * DISPLAY_UNITS)[:7], 3).tolist(), np.round(x[:7], 3).tolist(), bool(tr.lost), len(c.changes), bool(tr.settled), bool(tr.filter.settled), int(tr.suspicions), round(s.calibration.time_offset, 5)])
                    rows.append((c.t - base, np.linalg.norm(x[:3]), np.linalg.norm(x[3:6]), abs(x[6]), s.health.value, c.found))
                    if a.every and c.t - shown > a.every:
                        shown = c.t; q = m.status()["0"]
                        print(f"   {c.t - base:6.1f} {q['state']:10s} {q['deviation']} {q['sigma']} err {x[:7]} {q['reasons']} beyond {q['beyond_limit_s']}")
            R = np.array([r[:4] for r in rows]); h = [r[4] for r in rows]; ends = R[-15:]
            c = m._cameras[0]
            L = np.array(contrast.LOG); contrast.LOG.clear()
            print("  contrast: rms p10/50/90", np.round(np.nanpercentile(L[:, 3], [10, 50, 90]), 4), "unrelated p1/10/50/90", np.round(np.nanpercentile(L[:, 4], [1, 10, 50, 90]), 4), "mismatch p50/90/99", np.round(np.nanpercentile(L[:, 5], [50, 90, 99]), 3))
            np.save(f"/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/contrast_{name}_{start:g}_{case}.npy", L)
            with open("/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/traces.jsonl", "a") as f: f.write(json.dumps({"data": "real", "name": f"{name}/{start:g}/{case}" + ("/free" if a.free else ""), "knock": None if knock is None else round(at - base, 1), "start": start, "trace": trace}) + "\n")
            print(json.dumps({"camera": name, "from": start, "case": case, "knock_at": None if knock is None else round(at - base, 1), "said": said, "changes": [round(t - base, 1) for t in c.changes],
                "first_converged": next((round(float(r[0]), 1) for r in rows if r[4] == "converged"), None), "share": {q: round(h.count(q) / len(h), 2) for q in sorted(set(h))}, "keyframes": len(rows),
                "final_error": np.round(ends[:, 1:].mean(0), 2).tolist(), "max_rot_after_40s": round(float(R[R[:, 0] > start + 40, 1].max(initial=0)), 2), "problem": c.problem, "cpu_s": round(c.cpu, 1)}), flush=True)
