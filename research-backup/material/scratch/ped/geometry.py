"""Where grazing.py puts the pillar, for the test."""
import numpy as np
x, speed, pillar = 0.9, 1.2, -1.7
for v in ((0.1, 0.0),):
    for edge in (0.06, 0.0, -0.06):
        for turn in (-2.7, -3.2):
            t0 = 0.5 + (3.0 - turn) / speed; eye = np.array(v) * t0
            d = np.array([x, turn]) - eye; a = np.arctan2(d[1], d[0]) - np.arcsin(edge / np.linalg.norm(d))
            n = np.array([np.sin(a), -np.cos(a)]); s = (pillar - eye[1]) / np.sin(a); c = eye + s * np.array([np.cos(a), np.sin(a)]) + 0.25 * n * (1 if n[0] < 0 else -1)
            print(v, edge, turn, "pillar", np.round(c, 3), "eye at the turn", np.round(eye, 2))
