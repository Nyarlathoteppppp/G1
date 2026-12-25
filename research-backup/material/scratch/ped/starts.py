import sys, numpy as np, importlib.util
spec = importlib.util.spec_from_file_location("old", "/tmp/claude-0/s/952302915169/scratchpad/snap/blind/realtime/benchmarks/closed_loop_batch.py"); old = importlib.util.module_from_spec(spec); spec.loader.exec_module(old)
from realtime.benchmarks.closed_loop_batch import start_poses
for scene in ("crossing", "ledge"):
    a, b = old.start_poses(scene, 1040), start_poses(scene, 1040)
    d = [k for k in range(1040) if a[k] != b[k]]; print(scene, len(d), "of 1040 replaced; of 1000-1039:", [k for k in d if k >= 1000], "of 0-23:", [k for k in d if k < 24]); print([(k, a[k], b[k]) for k in d if k >= 1000][:4])
