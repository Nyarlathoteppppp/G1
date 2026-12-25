"""How long it takes to make one map of the running one and a large stored one."""
import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/bigmap")
src = open("/tmp/claude-0/s/952302915169/scratchpad/bigmap/loop.py").read().split("other = World")[0]
exec(src)
from realtime.geometry import rot
for nx, ny in ((3, 4), (6, 8)):
    for known in (False, True):
        s, run = big(nx, ny), MapServer(cfg)
        for p in packets[:60]: run.on_packet(p)
        run.stored = [s]
        if known: run.home = run.frame
        else: run.home = s.frame
        t = time.monotonic(); run.join(s, np.eye(4)); a = time.monotonic() - t
        t = time.monotonic(); run.background(1e4); b = time.monotonic() - t
        print(f"{18.3 * nx:.0f} x {7.3 * ny:.0f} m, {len(run.color) / 1e6:.1f} M voxels, frame known {known}: join {a:.2f} s, next round {b:.2f} s", flush=True)
