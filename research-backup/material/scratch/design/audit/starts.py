import numpy as np
from realtime.benchmarks.closed_loop_batch import start_poses
np.save("/tmp/claude-0/s/952302915169/scratchpad/design/audit/starts_crossing.npy", np.array(start_poses("crossing", 2000)))
