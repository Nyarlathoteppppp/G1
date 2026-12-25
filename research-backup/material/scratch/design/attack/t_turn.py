import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
specs = sys.argv[1].split("|"); Ls = [float(v) for v in sys.argv[2].split(",")]; speed = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0; tps = np.arange(*map(float, sys.argv[4].split(","))) if len(sys.argv) > 4 else np.arange(10.4, 13.7, 0.4)
for L in Ls:
    for spec in specs:
        R = [lab.run(S.turns(L, tp, 4.0, speed), spec, seed=int(k), max_time=tp + 2 * L / speed + 3.5) for k, tp in enumerate(tps)]
        print(f"turns {L} m past the way, {speed} m/s | {spec[:70]:70s} contact {sum(bool(r['contacts']) for r in R)}/{len(R)} at tp {[round(float(tp),1) for tp, r in zip(tps, R) if r['contacts']]} approach {[c['approach'] for r in R for c in r['contacts']]} gap {min(r['gap_m'] for r in R):5.2f} x_end {np.mean([r['x_end'] for r in R]):4.2f} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f} ms95 {max(r['ms_p95'] for r in R):5.1f} max {max(r['ms_max'] for r in R):5.1f}", flush=True)
