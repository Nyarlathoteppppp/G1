import numpy as np
from realtime.calibration.pairs import PairCalibrator
from realtime.tests.test_calibration import *
room, traj = Room(), Trajectory()
for contrast, noise_level in ((1.0, 1.5), (0.3, 1.5), (0.1, 1.5), (0.05, 1.5), (0.05, 3.0)):
    frames = []
    for t, im, cloud in views(room, traj, np.arange(4, 8, 0.5), gain=False):
        n = np.random.default_rng(int(10 * t)).normal(0, noise_level, im.shape)
        frames.append((t, np.clip(120 + contrast * (im - 120.0) + n, 0, 255).astype(np.uint8), cloud))
    for d in ([0, 0, 0, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0.6, 0.6, 0.6, 0.015], [2, 2, 2, 0.03], [8, 0, 0, 0], [0, 8, 0, 0], [5, 5, 5, 0], [0, 0, 0, 0.06]):
        for level in (1, 3):
            pc, x = PairCalibrator(CAMERA, traj, CONFIG), TRUE.plus(np.r_[np.radians(d[:3]), 0, 0, 0, d[3], 0])
            for f in frames: pc.add(f[1], f[0], f[2])
            pc.link(x, level)
            s = pc.sums(x, level)
            r = np.array([[q.rms, q.rms / q.mismatch, q.mismatch] for q in s])
            new = np.sqrt((r[:, 0] ** 2 - 4e-4) / np.maximum(r[:, 1] ** 2 - 4e-4, 4e-4))
            print(f"contrast {contrast} noise {noise_level} error {str(d):24s} level {level}: rms {np.median(r[:, 0]):.4f} unrelated {np.median(r[:, 1]):.4f} old {np.median(r[:, 2]):.2f} new {np.median(new):.2f} ({len(s)})")
