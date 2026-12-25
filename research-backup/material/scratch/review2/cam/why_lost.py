"""Which condition declares the camera lost when hands or arms are in the picture? usage: why_lost.py CAMERA VIEW..."""
import runpy, sys
import numpy as np
from realtime.calibration import online
from realtime.runtime import camera_monitor
offer = online.CameraTracker.offer
log = {}
def traced(self, image, t, cloud):
    out = offer(self, image, t, cloud)
    log.setdefault(id(self), []).append((round(t, 1), self.stage, self._refused, round(float(np.median(self._mismatch)), 2) if self._mismatch else None, len(self._mismatch), self.filter.groups, self.lost))
    return out
online.CameraTracker.offer = traced
camera = sys.argv[1]
sys.argv = ["arm.py", "3", "--camera", camera, "--seconds", "45", "--only", *sys.argv[2:]]
runpy.run_path("/tmp/claude-0/s/952302915169/scratchpad/review2/cam/arm.py", run_name="__main__")
for k, v in log.items():
    print("tracker", k, "(time, stage, refused in a row, median mismatch, n, groups, lost)"); print("  ", v[::6], v[-1])
