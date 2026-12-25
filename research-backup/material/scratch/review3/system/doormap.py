"""Prints the global grid around the doorway as the route planner sees it, before and after the man has left."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from scen import *
from realtime import _core
from realtime.navigation import navigator as N
import mid
real = N.GlobalPlanner.update; log = []; t0 = [0.0]
def upd(self, now, grid, local, T_odom, T_map_odom, start, report):
    n = self._last; r = real(self, now, grid, local, T_odom, T_map_odom, start, report)
    if self._last != n:
        live = grid.make_patch(-1, local, T_odom, compress=False); state, esdf, origin = grid.snapshot(live, T_map_odom, [self.goal.position])
        log.append((now, state, esdf, origin, None if self.path is None else np.array(self.path), np.array(start), local))
    return r
N.GlobalPlanner.update = upd
k = sys.argv[1]; w, a = S[k](); a["max_time"] = float(sys.argv[2]); men = []
r = run(w, hook=lambda t, b, v, n, o: men.append((t, w.walkers[0].p.copy())), **a); show(k, r)
x0, x1, y0, y1 = map(float, sys.argv[4].split(","))
for q in map(float, sys.argv[3].split(",")):
    now, state, esdf, o, path, start, local = min(log, key=lambda e: abs(e[0] - q)); m = min(men, key=lambda e: abs(e[0] - now))[1]
    print(f"--- t={now:.1f} man at {m.round(2)} robot {start.round(2)} path {'none' if path is None else (path[0].round(2), path[-1].round(2))}   (. free, # obstacle, v drop, blank unknown; rows y={y1}..{y0}, columns x={x0}..{x1}, 5 cm)")
    ix = np.floor((np.arange(x0, x1, 0.05) + 0.025 - o[0]) / 0.05).astype(int)
    for y in np.arange(y1, y0, -0.05):
        j = int(np.floor((y - 0.025 - o[1]) / 0.05))
        print(f"{y:5.2f} " + "".join(" .#v"[state[j, i]] if 0 <= j < state.shape[0] and 0 <= i < state.shape[1] else "?" for i in ix))
