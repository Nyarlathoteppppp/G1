"""CPU time of one search, 20 places in each of two maps, both sets"""
import time
from pathlib import Path
import numpy as np
import realtime
from realtime.config import g1
from realtime.geometry import make, rot
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.stored import StoredMap
work, c, ms = Path("/tmp/claude-0/s/952302915169/scratchpad/relo2"), g1.core_config(), []
for m in (0, 2):
    s = StoredMap.load(work / f"map{m}", c.color, c.backend)[0]
    check = ConsistencyCheck(s.grid, s.color)
    for name in ("places", "places_changed"):
        q = np.load(work / f"{name}.npz")
        clouds, T, rng = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"], np.random.default_rng(m)
        for i in range(0, 120, 6):
            D = make(rot("z", float(rng.uniform(-np.pi, np.pi))), [*rng.uniform(-5, 5, 2), 0.0])
            t = time.process_time()
            s.backend.relocalize(clouds[i], D @ T[i], check=check)
            ms.append(1e3 * (time.process_time() - t))
print(realtime.__path__, "CPU ms per search: median %.0f, 90 %% %.0f, longest %.0f" % (np.median(ms), np.percentile(ms, 90), max(ms)))
