import time
from realtime.benchmarks import fault_matrix as f
t = time.time()
print("office", f.poses("office", 4)); print("crossing", f.poses("crossing", 4)); print(round(time.time() - t, 1), "s")
