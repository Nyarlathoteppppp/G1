import numpy as np
from realtime.tests.test_path_model import walk, around
for f, p, n in ((None, None, "alone"), (.6, around(1), "left"), (.6, around(-1), "right")):
    o = walk(f, p); print(n, "command", o.command.round(3), "end of the rollout", np.asarray(o.local_path)[-1].round(3))
