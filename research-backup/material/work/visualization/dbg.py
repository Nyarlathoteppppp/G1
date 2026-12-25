from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.visualization import live
import logging;logging.basicConfig()
sim = ClosedLoop(SCENES["crossing"](), RunConfig(0, 5.0, camera="forward"))
view = live.LiveView(sim.core, port=0)
n=[0]
def f():
    n[0]+=1;view.update(sim.robot.t)
sim.every(0.05, 0.1, f)
r=sim.run();print(n,r['time_s'],r['mode'],r['wall_s'],view.stats(),sim.core.lat.summary()['events'], view.latest.keys())
