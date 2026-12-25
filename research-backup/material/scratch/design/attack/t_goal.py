import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
specs = sys.argv[1].split("|"); yaws = [None if v == "none" else float(v) for v in sys.argv[2].split(",")]; offs = [float(v) for v in sys.argv[3].split(",")]; n = int(sys.argv[4]) if len(sys.argv) > 4 else 4; T = float(sys.argv[5]) if len(sys.argv) > 5 else 45
for yaw in yaws:
    for off in offs:
        for spec in specs:
            R = [lab.run(S.on_line((4.0, 0.0), 4.0 + off, 1.0, 4.0, 2.0 * k, 9, yaw), spec, seed=k, max_time=T) for k in range(n)]
            hits = [c for r in R for c in r["contacts"]]
            print(f"goal {off:4.1f} m beside the line, goal yaw {yaw} | {spec[:50]:50s} contact {sum(bool(r['contacts']) for r in R)}/{n} {[(c['t'], c['approach'], c['mode']) for c in hits]} gap {min(r['gap_m'] for r in R):5.2f} | {[r['mode'] for r in R]} time {[r['time_s'] for r in R]} stood {[r['stood_s'] for r in R]} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f}", flush=True)
