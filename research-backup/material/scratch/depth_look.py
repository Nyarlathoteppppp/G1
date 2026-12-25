import numpy as np, cv2
from pathlib import Path
from realtime.sensors.grandtour import GrandTourMission
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
root = Path(m.root) / "img"
for n in ("depth_camera_front_upper", "depth_camera_front_lower"):
    g = m.group(n)
    print(n, {k: g[k].shape for k in g})
    t = g["timestamp"][:]
    print("  rate", np.round(1 / np.median(np.diff(t)), 2), "jitter ms", np.round(np.percentile(np.diff(t), [1, 50, 99]) * 1e3, 1), "first", t[0])
    for i in (300, 1500, 3000):
        z = cv2.imread(str(root / n / f"{i:06d}.png"), cv2.IMREAD_UNCHANGED)
        if i == 300: print("  dtype", z.dtype, z.shape)
        v = z[z > 0]
        print("  frame", i, "valid", round(float((z > 0).mean()), 3), "range pct 1/10/50/90/99", np.percentile(v, [1, 10, 50, 90, 99]) if len(v) else None)
lid = m.group("livox_points")
print({k: lid[k].shape for k in lid if k != "x"})
