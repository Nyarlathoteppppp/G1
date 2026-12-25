"""Finding 9, second way: counters of a control process that has been restarted (or of a restarted mapping process)."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Report
ps, _ = packets(5.0)
for seen, now in (((0, 0), (0, 0)), ((6, 1), (0, 0)), ((0, 0), (6, 1))):
    m = MapServer(g1.core_config())
    for p in ps[:20]: m.on_packet(p)
    pl = m.planner; pl._seen = seen; g = pl.explore(); m.background(1.0)
    f = None if pl._frontier is None else np.round(pl._frontier, 2).tolist()
    m.report = Report(1.1, g.id, "explore", *now); m.background(1.2)
    print(f"planner remembers {seen}, control reports {now}: chosen frontier {f}, put aside untried 0.2 s later: {np.round(pl._visited, 2).tolist()}")
