import numpy as np, cv2
from pathlib import Path
root = Path("/home/user/data/grandtour/2024-11-11-16-14-23/img")
rows = []
for n in ("depth_camera_front_upper", "depth_camera_front_lower"):
    r = []
    for i in (300, 1500, 3000):
        z = cv2.imread(str(root / n / f"{i:06d}.png"), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000
        lo, hi = (0.5, 4.0) if "upper" in n else (0.3, 1.0)
        c = cv2.applyColorMap((np.clip((z - lo) / (hi - lo), 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        c[z == 0] = 0
        r.append(c)
    rows.append(np.hstack(r))
cv2.imwrite("/tmp/claude-0/s/952302915169/scratchpad/depth_view.png", cv2.resize(np.vstack(rows), None, fx=0.6, fy=0.6, interpolation=cv2.INTER_AREA))
