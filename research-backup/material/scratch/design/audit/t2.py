import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2, hybrid as H
for s in (1000, 1010, 1036):
    t0 = time.time(); h = H.Real(s, 1); r = B2.run("crossing", s, B2.FULL, hook=h, live=H.Live)
    print(s, r["mode"], r["time_s"], r["path_m"], "disc", r["disc"], "body", r["body"], "at", r["t_body"], round(time.time() - t0, 1), "s")
