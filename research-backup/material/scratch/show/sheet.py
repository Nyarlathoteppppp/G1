import sys, numpy as np, cv2
from realtime.sensors.grandtour import GrandTourMission
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
for name in ("hdr_front", "alphasense_front_center"):
    s = m.image_stamps(name); cam = m.camera(name)
    print(name, len(s), s[-1] - s[0], cam.width, cam.height, flush=True)
    rows = []
    ks = np.linspace(0, len(s) - 1, 40).astype(int)
    tiles = []
    for k in ks:
        im = m.image(name, int(k), cam).image
        im = cv2.resize(im, (360, int(360 * im.shape[0] / im.shape[1])))
        cv2.putText(im, f"{k} {s[k]-s[0]:.0f}s", (6, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        tiles.append(im)
    cv2.imwrite(sys.argv[1] + f"/sheet_{name}.jpg", np.vstack([np.hstack(tiles[i:i + 8]) for i in range(0, 40, 8)]))
