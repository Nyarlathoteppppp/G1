import sys
import importlib.util
spec = importlib.util.spec_from_file_location("grid", "/tmp/claude-0/s/952302915169/scratchpad/ped/grid.py"); g = importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
x, d, v = map(float, sys.argv[1:4]); tr = []
print("best", g.oracle(x, d, v)); print("result", g.closed(x, d, v, g.settings(sys.argv[4] if len(sys.argv) > 4 else ""), trace=tr))
print("   t      x     y    yaw    vx    vy    wz   | plan vx  vy    wz  | person y  gap")
for r in tr: print(" ".join(f"{float(k):6.2f}" for k in r))
