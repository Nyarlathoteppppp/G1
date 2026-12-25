"""Camera file that is 0.8 deg and 10 ms wrong for the lens `forward` of the simulation."""
import sys
from pathlib import Path
from realtime.calibration.state import CameraCalibration, injection
from realtime.sensors.camera_file import named_camera, save_camera
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
for f in out.glob("*.toml"): f.unlink()
cam = named_camera("forward", (320, 240))
save_camera(out / "wrong.toml", CameraCalibration.of(cam).plus(injection(0.8, 0.0, 10.0)).apply(cam), {}, "wrong on purpose")
save_camera(out / "right.toml", cam, {}, "right")
