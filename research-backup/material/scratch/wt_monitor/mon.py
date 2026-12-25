"""Replays a recorded run into CameraMonitor. Scratch only."""
import argparse, json, pickle, time, zlib
import numpy as np
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.messages import PoseHistory, ScanPacket
from realtime.sensors.camera_file import named_camera
import sys; sys.path.append('/tmp/claude-0/s/952302915169/scratchpad/wt_monitor'); import contrast

ap = argparse.ArgumentParser()
ap.add_argument("file"); ap.add_argument("--error", type=float, nargs=3, default=(0, 0, 0)); ap.add_argument("--every", type=float, default=10.0)
ap.add_argument("--stop", type=float, default=1e9); ap.add_argument("--adopt", action="store_true"); ap.add_argument("--start", type=float, default=0.0)
ap.add_argument("--knock", type=float, nargs=4); ap.add_argument("--axis", type=float, nargs=8); ap.add_argument("--quiet", action="store_true"); ap.add_argument("--status", action="store_true")
a = ap.parse_args()
np.set_printoptions(precision=2, suppress=True, linewidth=200)
f = open(a.file, "rb"); events = []
while True:
    try: events.append(pickle.load(f))
    except EOFError: break
end = events[-1][1]
cam = named_camera(end["camera"], end["size"])
truth = CameraCalibration.of(cam)
if end["error"]: truth = truth.plus(injection(*end["error"][:3]))
d = injection(*a.error) if a.axis is None else np.array(a.axis) / DISPLAY_UNITS
believed = truth.plus(-d).apply(cam)
now, said = 0.0, []
def say(text): said.append((round(now, 1), text)); print(f"  [{now:6.1f}] {text}")
poses = PoseHistory(30.0)
seen, now_true = poses, lambda t: truth
if a.knock:
    from realtime.benchmarks.calibration_grandtour import MovedCamera
    seen, moved = MovedCamera(poses, truth, a.knock[3], injection(*a.knock[:3])), truth.plus(injection(*a.knock[:3]))
    now_true = lambda t: truth if t < a.knock[3] else moved
m = CameraMonitor(seen, MonitorConfig(adopt=a.adopt), say=say)
shown, wall, slow = 0.0, [], []
states, conv, trace, tr = [], None, [], None
for e in events:
    if e[0] == "packet":
        p = ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8))
        if p.t < a.start or p.t > a.stop: continue
        now = p.t
        poses.add(p.trajectory)
        w = time.perf_counter(); m.on_scan(p); wall.append(1e3 * (time.perf_counter() - w))
        n = m._cameras[0].keyframes if m._cameras else 0
        w = time.perf_counter(); m.step(); w = 1e3 * (time.perf_counter() - w)
        if m._cameras and m._cameras[0].keyframes > n:
            slow.append(w)
            c = m._cameras[0]; x = c.status.calibration.minus(now_true(c.t)) * DISPLAY_UNITS
            states.append((now, np.linalg.norm(x[:3]), np.linalg.norm(x[3:6]), abs(x[6]), c.status.health.value))
            dev = c.status.calibration.minus(CameraCalibration.of(believed)) * DISPLAY_UNITS
            tr = c.tracker if c.tracker is not None else tr
            trace.append([round(now, 2), tr.level, c.status.health.value, np.round(dev[:7], 3).tolist(), np.round((c.status.sigma * DISPLAY_UNITS)[:7], 3).tolist(), np.round(x[:7], 3).tolist(), bool(tr.lost), len(c.changes), bool(tr.settled), bool(tr.filter.settled), int(tr.suspicions)])
            if conv is None and states[-1][4] == "converged": conv = now
            if now - shown >= a.every and not a.quiet:
                shown = now; r = m.status()["0"]
                print(f"  {now:6.1f} {r['state']:10s} dev {r['deviation']} sig {r['sigma']} found {r['finding']} {r['for_s']} err {x[:7]} {r['reasons'][:2]}")
    elif e[0] == "image" and a.start < e[1] < a.stop:
        w = time.perf_counter(); m.offer_image(0, believed, e[3], e[2]); wall.append(1e3 * (time.perf_counter() - w))
with open("/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/traces.jsonl", "a") as f: f.write(json.dumps({"data": "sim", "name": f"{a.file.split('/')[-1]}/{a.error}", "knock": None, "start": a.start, "trace": trace}) + "\n")
S = np.array([s[:4] for s in states])
print(f"{a.file.split('/')[-1]} error {a.axis or a.error} knock {a.knock} changes {[round(t, 1) for t in m._cameras[0].changes]}: warnings {[t for t, _ in said]} converged {conv} share {np.mean([s[4] == 'converged' for s in states]):.2f}"
      f" final rot {S[-10:, 1].mean():.3f} deg, trans {S[-10:, 2].mean():.2f} cm, time {S[-10:, 3].mean():.2f} ms; after 40 s max rot {S[S[:, 0] > 40, 1].max(initial=0):.2f} time {S[S[:, 0] > 40, 3].max(initial=0):.1f}"
      f" | keyframes {len(states)} step ms p50 {np.median(slow):.0f} p95 {np.percentile(slow, 95):.0f} max {max(slow):.0f}; loop us p50 {1e3 * np.median(wall):.0f} p95 {1e3 * np.percentile(wall, 95):.0f} max {1e3 * max(wall):.0f}")
if a.status: print(json.dumps(m.status(), indent=1))

L = np.array(contrast.LOG)
print("  contrast: rms p10/50/90", np.round(np.nanpercentile(L[:, 3], [10, 50, 90]), 4), "unrelated", np.round(np.nanpercentile(L[:, 4], [1, 10, 50, 90]), 4), "mismatch p50/90/99", np.round(np.nanpercentile(L[:, 5], [50, 90, 99]), 3))
np.save("/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/contrast_last.npy", L)
