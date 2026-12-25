"""The real program (all processes, wall clock, simulated robot). The simulated lens sits 0.7 degrees (1.2 deg spread over three axes, 0.4 each) and 12 ms away from the camera file,
as after a knock; nothing else differs from `app run --sim office --camera cam.toml --camera-monitor adopt --autosave ...`.
A driver walks the robot between goals with the requests an operator uses. After the monitor has adopted a calibration the mapping
process is killed once, as `--inject kill:mapping:...` does, and the supervisor starts it again.
usage: adopt_live.py OUT_DIR [adopt|watch]"""
import json, os, re, signal, subprocess, sys, threading, time
from pathlib import Path
import numpy as np
from realtime.calibration.state import CameraCalibration, injection
from realtime.runtime import app
from realtime.runtime.links import ask
from realtime.sensors.camera_file import load_camera, named_camera, save_camera
from realtime.sensors.types import CameraModel

out, mode = Path(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else "adopt"
out.mkdir(parents=True, exist_ok=True)
for f in out.glob("*.toml"):
    f.unlink()
believed, real = out / "cam.toml", out / "real_lens.toml"
cam = named_camera("forward", (320, 240))
save_camera(believed, cam, {"driver": "v4l2", "device": 0}, "what the operator has calibrated")
save_camera(real, CameraCalibration.of(cam).plus(injection(1.2 / 3 ** 0.5, 0.0, 12.0)).apply(cam), {}, "where the lens really is")

init, killed = app.Child.__init__, threading.Event()
children = {}
def child(self, name, args, *a, **k):
    if name == "robot":
        args = [str(real) if x == str(believed) else x for x in args]
    init(self, name, args, *a, **k)
    children[name] = self
app.Child.__init__ = child

P = "rcam_"
T0 = time.monotonic()
def req(to, **m):
    try:
        return ask(to, m, 3.0, P)
    except Exception as e:
        return {"error": repr(e)}
def log(*x):
    print(f"[{time.monotonic() - T0:7.2f}] driver:", *x, flush=True)
def cams():
    s = req("mapping", do="status")
    return s.get("cameras", {}).get("0", {}), s
def driver():
    time.sleep(8)
    goals, k, arrived, last = [(3.0, 0.0), (0.2, 2.4), (5.0, 2.9), (0.0, 0.0)], 0, None, ""
    while True:
        time.sleep(0.7)
        c, s = cams()
        now = time.monotonic() - T0
        d = c.get("deviation") or {}
        line = f"{c.get('state')} finding={c.get('finding')} warning={c.get('warning')} deviation={d.get('deg')} deg {d.get('ms')} ms adopted={len(c.get('adopted') or [])} mode={s.get('mode')} safety={s.get('safety')}"
        if line != last:
            log(line); last = line
        if s.get("safety") == "ready":
            req("control", do="arm")
        if s.get("mode") in ("idle", "arrived", "failed"):
            arrived = arrived or now
            if now - arrived > 6.0 or k == 0:      # it rests for a moment at every goal
                g = goals[k % len(goals)]; k += 1; arrived = None
                log("goto", g, req("mapping", do="goto", x=g[0], y=g[1], yaw=None, here=True))
        if c.get("adopted") and not killed.is_set():
            killed.set()
            time.sleep(10)                         # one autosave with the new calibration
            log("status before the kill", json.dumps(cams()[0]))
            children["mapping"].process.send_signal(signal.SIGKILL)
            log("mapping process killed")
if __name__ == "__main__":
    threading.Thread(target=driver, daemon=True).start()
    sys.argv = ["app", "run", "--sim", "office", "--camera", str(believed), "--camera-monitor", mode, "--prefix", P, "--no-mission",
                "--duration", os.environ.get("DURATION", "150"), "--autosave", str(out / "auto"), "--autosave-period", "8", "--log", str(out / "log")]
    app.main()
