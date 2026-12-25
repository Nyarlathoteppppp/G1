import numpy as np
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.world import SCENES
print(sorted(SCENES))
for scene in ("office", "crossing"):
    w = SCENES[scene]()
    print(scene, "start", w.start, "goal", w.goal, "target", w.target, "walkers", [(k.route, k.speed, k.start, k.loop, k.reactive) for k in w.walkers])
    for k, p in enumerate(start_poses(scene, 12)):
        print("  ", k, p, "distance %.1f" % np.hypot(p[0] - w.goal[0], p[1] - w.goal[1]))
