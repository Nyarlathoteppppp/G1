import sys, pickle, numpy as np, cv2; sys.path.insert(0, '/home/user/G1')
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.visualization.plan_view import local_view
stop = float(sys.argv[1]); legs = '--no-legs' not in sys.argv
sim = ClosedLoop(SCENES['office'](), RunConfig(0, stop, legs=legs, progress=False)); rep = sim.run(); c = sim.core; nav = c.last_nav
cv2.imwrite(sys.argv[2], local_view(c, nav, 5))
print({k: getattr(nav, k) for k in ('mode', 'speed_limit', 'free_distance', 'note', 'command', 'observation_age')})
print('tracks', [(np.round(t.position, 2), np.round(t.velocity, 2), round(t.radius, 2)) for t in c.local.tracks])
print('ground offset', c._ground_offset, 'keyframes', len(c.backend.keyframes), 'grid', c.grid.state.shape, 'path len', None if nav.global_path is None else len(nav.global_path), 'safety', c.last_safety)
T, v, age = c.body_pose(c.last_scan.t); lm = c.local; o = np.asarray(lm.grid_origin); q = np.floor((T[:2, 3] - o) / lm.config.cell).astype(int); s = lm.state; g = lm.ground
np.set_printoptions(linewidth=250, precision=2, suppress=True)
w = 16; print('state around robot (0 unknown 1 free 2 obst 3 drop), up = +y'); print('\n'.join(''.join('?.#D'[min(3, x)] for x in row) for row in s[q[1] - w:q[1] + 2 * w, q[0] - w:q[0] + w][::-1]))
np.savez(sys.argv[2].replace('.png', '.npz'), state=s, ground=g, esdf=lm.esdf, origin=o, T=T)
print(rep['timeline'], rep['collisions'], rep['core'])
