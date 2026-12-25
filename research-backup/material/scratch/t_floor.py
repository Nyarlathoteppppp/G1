import sys; sys.path.insert(0,'/home/user/G1')
from realtime.simulation.world import SCENES
from realtime.benchmarks.closed_loop_batch import start_poses
w=SCENES['ledge'](); print(w.floor_height(3.55,-1.25), w.floor_height(3.0,0), w.floor_height(6,0), w.floor_height(4.5,2.5))
print(start_poses('ledge', 9, 0)); print(start_poses('ledge', 9, 1))
