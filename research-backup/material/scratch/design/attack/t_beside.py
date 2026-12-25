import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
for w, s in ((9, 0.65), (9, 0.8), (9, 1.0), (2.0, 0.65)):
    for spec in ("old", "design", "draft"):
        for a in (0.0, 0.3):
            tr = []; r = lab.run(S.beside(w, s, a), spec, seed=0, max_time=20, trace=tr)
            q = tr[-1]["q"]; v = np.array([k["out"].command[:2] for k in tr if k["t"] > 7]); 
            print(f"width {w} person {s} left {a} ahead | {spec:7s} | after 13.8 s: x {q[0]:5.2f} y {q[1]:5.2f} yaw {q[2]:5.2f} gap {r['gap_m']:5.2f} wall {r['wall_m']:5.2f} jumps/s {r['jumps_per_s']:4.2f}  vy<-0.2 in {np.mean(v[:,1]<-.2)*100:3.0f} % of the calls, vx<=0 in {np.mean(v[:,0]<=0.01)*100:3.0f} %", flush=True)
