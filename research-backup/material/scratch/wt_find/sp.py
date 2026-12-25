from realtime.benchmarks.closed_loop_batch import start_poses
for k, s in enumerate(start_poses("office", 14, seed=7)): print(k, s)
