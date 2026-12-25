"""Prints what the planner knew about the pedestrians before a contact."""
import sys, numpy as np; sys.path.insert(0, '/home/user/G1')
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import transform
seed, t0, t1 = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]); np.set_printoptions(precision=2, suppress=True, linewidth=200)
sim = ClosedLoop(SCENES['crossing'](), RunConfig(seed, t1, progress=False)); c = sim.core; orig = sim._plan; n = [0]
def plan():
    orig(); t = sim.robot.t; nav = c.last_nav
    if nav is None or t < t0 or sim.T_true_map is None: return
    n[0] += 1
    p = sim.robot.pose(); W = [(w.position(), w.velocity(t)) for w in sim.world.walkers]
    tr = [(np.round(transform(sim.T_true_map, np.array([[*k.position, 0.]]))[0, :2], 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2), k.hits) for k in c.local.tracks]
    print(f"{t:6.2f} robot {np.round(p, 2)} v {np.round(sim.robot.velocity(), 2)} cmd {np.round(nav.command, 2)} mode {nav.mode.value} lim {nav.speed_limit:.2f} safety {c.last_safety.reasons if c.last_safety else ''} | walker0 {np.round(W[0][0], 2)} {np.round(W[0][1], 2)} w1 {np.round(W[1][0], 2)} | tracks {tr}")
sim._plan = plan
r = sim.run(); print(r['collisions'], r['time_s'])
