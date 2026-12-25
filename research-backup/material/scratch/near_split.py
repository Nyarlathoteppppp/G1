import numpy as np
for name in ("depth_camera_front_upper", "depth_camera_front_lower"):
    R = np.load(f"/tmp/claude-0/s/952302915169/scratchpad/near/{name}.npy")
    R = R[(R[:, 1] < 2.0) & (np.abs(R[:, 2]) < 0.10)]
    fr = np.unique(R[:, 0]); P, inner, raw = [], [], []
    for f in fr:
        q = R[R[:, 0] == f]
        if len(q) < 800: continue
        A = np.column_stack([np.ones(len(q)), q[:, 3], q[:, 4]])                  # offset, along x, along y of the IMU frame
        w = 1 / (0.005 + 0.004 * q[:, 1] ** 2)
        for _ in range(5):
            c = np.linalg.lstsq(A * w[:, None], q[:, 2] * w, rcond=None)[0]
            e = q[:, 2] - A @ c; w = 1 / (0.005 + 0.004 * q[:, 1] ** 2) / np.maximum(1, np.abs(e) / 0.02)
        P.append(c); inner.append([1.4826 * np.median(np.abs(e[(q[:, 1] >= a) & (q[:, 1] < b)])) if ((q[:, 1] >= a) & (q[:, 1] < b)).sum() > 50 else np.nan for a, b in ((0.3, .6), (.6, 1), (1, 1.5), (1.5, 2))])
        raw.append(np.median(q[:, 2]))
    P, inner = np.array(P), np.array(inner)
    med = np.median(P, 0)
    print(name, "frames", len(P))
    print("  fixed part: offset %.2f cm, tilt x %.2f deg, tilt y %.2f deg" % (med[0] * 100, np.degrees(med[1]), np.degrees(med[2])))
    s = 1.4826 * np.median(np.abs(P - med), 0)
    print("  frame to frame: offset %.2f cm, tilt x %.2f deg, tilt y %.2f deg" % (s[0] * 100, np.degrees(s[1]), np.degrees(s[2])))
    print("  height error at 1 m ahead of the lens, frame to frame: %.2f cm" % (1.4826 * np.median(np.abs((P - med) @ [1, 1.0, 0])) * 100))
    print("  inside one frame (after the plane), sigma per distance cm:", np.round(np.nanmedian(inner, 0) * 100, 2))
