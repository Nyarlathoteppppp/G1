"""Finds local-map obstacles where the simulated world has nothing."""
import sys, numpy as np; sys.path.insert(0, '/home/user/G1')
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import inv, transform
seed, stop = int(sys.argv[1]), float(sys.argv[2])
sim = ClosedLoop(SCENES['office'](), RunConfig(seed, stop, progress=False)); c = sim.core
seen = {}; orig = c.on_scan; np.set_printoptions(precision=3, suppress=True, linewidth=180)
def on_scan(scan, *a, **k):
    r = orig(scan, *a, **k)
    if r is None: return r
    lm = c.local; s = lm.state; o = np.asarray(lm.grid_origin); cell = lm.config.cell
    yy, xx = np.nonzero(s == 2); P = np.column_stack([o[0] + (xx + .5) * cell, o[1] + (yy + .5) * cell, np.zeros(len(xx))])
    bp = c.body_pose(sim.robot.t)
    if bp is None or sim.T_true_map is None: return r
    T, v, age = bp; near = np.linalg.norm(P[:, :2] - T[:2, 3], axis=1) < 2.2
    P, xx, yy = P[near], xx[near], yy[near]
    W = transform(sim.T_true_map, P)
    bad = np.array([sim.world.clearance(np.array([*w[:2], 0.0])) > 0.35 for w in W], bool) if len(W) else np.zeros(0, bool)
    if bad.any():
        occ = np.asarray(lm.occupied_voxels()); g = lm.ground
        for k_ in np.nonzero(bad)[0]:
            key = (round(P[k_, 0] / cell), round(P[k_, 1] / cell))
            if key in seen: seen[key][1] = sim.robot.t; continue
            m = (np.abs(occ[:, :2] - P[k_, :2]) < cell * .6).all(1)
            seen[key] = [sim.robot.t, sim.robot.t]
            if len(seen) < 60:
                d = np.linalg.norm(P[k_, :2] - T[:2, 3]); a = np.degrees(np.arctan2(*(P[k_, :2] - T[:2, 3])[::-1]) - np.arctan2(T[1, 0], T[0, 0]))
                pts = np.asarray(c.lio.last_points_imu()); q = transform(np.asarray(r.lio.T_world_imu), pts[:, :3]); mm = (np.abs(q[:, :2] - P[k_, :2]) < cell * .5).all(1)
                print('   raw z-ground:', np.round(np.sort(q[mm, 2]) - g[yy[k_], xx[k_]], 3)[-12:], 'n', mm.sum(), 'sensor-frame', np.round(pts[mm][np.argsort(q[mm, 2])][-2:], 3).tolist())
                print(f"t={sim.robot.t:6.2f} r={d:.2f} bearing={(a + 180) % 360 - 180:6.1f} ground={g[yy[k_], xx[k_]]:.3f} occ z={np.sort(occ[m, 2])} world={W[k_, :2]}")
    return r
c.on_scan = on_scan
rep = sim.run(); print('phantoms', len(seen), 'lifetime p50/max', np.percentile([b - a for a, b in seen.values()], [50, 100]) if seen else None); print(rep['goal_distance_m'], rep['timeline'])
