"""How long does the robot need to get out of somebody's way? Response model of encounters.Body with the slew limit of the gate, no sway."""
import numpy as np
from common import DISCS
from body import simulate
CMD = [(vx, vy, wz) for vx in (-0.3, 0.0, 0.25, 0.5) for vy in (-0.3, 0.0, 0.3) for wz in (-0.6, -0.3, 0.0, 0.3, 0.6) if not (vx < 0 and vy != 0 and abs(wz) > 0.1)]
N, DT = 250, 0.02
def need(o, v, yaw=0.0, room=0.05):
    U = np.repeat(np.array(CMD, float)[:, None], N, 1)
    Q, V = simulate([o, 0.0, yaw], [v * np.cos(0), 0, 0], [v, 0, 0], U)
    c, s = np.cos(Q[..., 2]), np.sin(Q[..., 2])
    hi = np.max([Q[..., 0] + c * x - s * y + r for x, y, r in DISCS], 0); lo = np.min([Q[..., 0] + c * x - s * y - r for x, y, r in DISCS], 0)
    out = (hi < -0.22 - room) | (lo > 0.22 + room)
    bad = ~out; last = np.where(bad.any(1), N - np.argmax(bad[:, ::-1], 1), 0) * DT      # last moment inside the lane
    k = int(np.argmin(last)); return last[k], CMD[k]
for yaw in (0, 90):
    print(f"robot heading {yaw} deg to the direction across the line; seconds until it is 5 cm out of the lane, with the best command (from the decision on)")
    print("  offset of the pelvis [m]  " + "  ".join(f"{o:+.2f}" for o in np.arange(-0.8, 0.61, 0.2)))
    for v in (0.0, 0.25, 0.49):
        r = [need(o, v, np.radians(yaw)) for o in np.arange(-0.8, 0.61, 0.2)]
        print(f"  walking {v:.2f} m/s:         " + "  ".join(f"{t:5.2f}" for t, _ in r)); print("                            " + " ".join(f"({c[0]:.1f},{c[1]:.1f})" for _, c in r))
print("warning needed = that + 0.4-0.5 s until the tracker has the new direction and the command arrives; available = (distance - 0.47 m) / speed of the person")
