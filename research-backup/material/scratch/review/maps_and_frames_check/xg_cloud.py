"""`recent_cloud` is computed in every background round (5 Hz) while a stored map waits, also when no search is due."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run(); cfg = g1.core_config(); m = MapServer(cfg)
t = []
for p in packets:
    m.on_packet(p); a = time.process_time(); m.backend.recent_cloud(); t.append(time.process_time() - a)
print(f"recent_cloud: CPU time P50 {np.percentile(t, 50) * 1e3:.1f} ms, P95 {np.percentile(t, 95) * 1e3:.1f} ms -> {5 * np.mean(t) * 100:.1f} % of a core at 5 Hz")
still = shifted([packets[5]] * 60, 9.0, np.eye(4), 0.0); m = MapServer(cfg)
for p in still: m.on_packet(p)
a = time.process_time(); [m.backend.recent_cloud() for _ in range(10)]; print(f"standing robot, {len(m.backend._parts)} scans collected: {(time.process_time() - a) * 100:.1f} ms")
