"""Swept-width numbers for the planner: lateral sway of pelvis, lidar and feet about the mean path (12-DoF demo policy, simulation)."""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/g1if/scripts")
import g1_sim
R = "/home/user/ref/unitreerobotics/unitree_rl_gym/"; xml = R + "resources/robots/g1_description/scene.xml"
for cmd in ((.3, 0, 0), (.5, 0, 0), (1., 0, 0), (0, 0, .5), (0, 0, 0)):
    w = g1_sim.G1Walker(xml, R + "deploy/pre_train/g1/motion.pt"); P, F, Y = [], [], []
    ids = [w.m.body(n).id for n in ("left_ankle_roll_link", "right_ankle_roll_link")]
    for i in range(6000):
        w.substep(cmd)
        if i > 1000 and i % 5 == 0: P.append(np.r_[w.d.qpos[:2], w.d.site("lidar").xpos[:2]]); F.append(np.r_[w.d.xpos[ids[0]][:2], w.d.xpos[ids[1]][:2]]); Y.append(w.yaw)
    P, F, Y = np.array(P), np.array(F), np.unwrap(Y); t = np.arange(len(P)) * .01
    if cmd[2] == 0:
        n = lambda X: X - np.stack([np.polyval(np.polyfit(t, X[:, k], 3), t) for k in range(2)], 1); psi = np.polyval(np.polyfit(t, Y, 3), t); lat = lambda E: -np.sin(psi) * E[:, 0] + np.cos(psi) * E[:, 1]
        a, b = lat(n(P[:, :2])), lat(n(P[:, 2:])); ctr = np.stack([np.polyval(np.polyfit(t, P[:, k], 3), t) for k in range(2)], 1); fl = np.r_[lat(F[:, :2] - ctr), lat(F[:, 2:] - ctr)]
        print(f"cmd {cmd}: pelvis lateral p-p {np.ptp(a)*1000:.0f} mm, lidar {np.ptp(b)*1000:.0f} mm; ankles reach {fl.min():+.3f}..{fl.max():+.3f} m about path; yaw wobble p-p {np.degrees(np.ptp(Y - psi)):.1f} deg; fallen={w.fallen}")
    else:
        c = P[:, :2] - P[:, :2].mean(0); print(f"cmd {cmd}: turning on the spot, pelvis drifts within radius {np.linalg.norm(c, axis=1).max():.3f} m over {t[-1]:.0f} s; feet reach {max(np.linalg.norm(F[:, :2]-P[:, :2], axis=1).max(), np.linalg.norm(F[:, 2:]-P[:, :2], axis=1).max()):.3f} m from pelvis; fallen={w.fallen}")
