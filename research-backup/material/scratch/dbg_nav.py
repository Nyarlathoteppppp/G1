import sys, numpy as np, cv2
from realtime.simulation.closed_loop import *
from realtime.simulation.world import SCENES
from realtime.visualization.plan_view import local_view
scene, tmax = sys.argv[1], float(sys.argv[2]); shots=[float(v) for v in sys.argv[3].split(',')]
sim = ClosedLoop(SCENES[scene](), RunConfig(0, tmax))
orig = sim._plan; imgs=[]; log=[]
def plan():
    orig(); t=sim.robot.t; c=sim.core; n=c.last_nav
    if n is None: return
    log.append((t, n.mode.value, np.round(n.command,2).tolist(), round(n.speed_limit,2), round(n.free_distance,2), n.note, c.nav.stats.get('admissible'), round(n.clearance,2), len(c.local.tracks), c.last_scan.local.dynamic_points if c.last_scan and c.last_scan.local else None))
    if shots and t>=shots[0]:
        shots.pop(0); imgs.append(local_view(c,n,5))
sim._plan = plan
r=sim.run()
for l in log[::4]: print(*l)
cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/dbg_nav.png', np.hstack(imgs))
print(r['mode'], r['time_s'], r['goal_distance_m'], r['timeline'])
