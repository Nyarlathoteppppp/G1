import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
specs = sys.argv[1].split("|"); widths = [float(v) for v in sys.argv[2].split(",")]; places = sys.argv[3].split(","); speed = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0; phases = int(sys.argv[5]) if len(sys.argv) > 5 else 3
for w in widths:
    for place in places:
        y = {"middle": 0.0, "wall": w / 2 - 0.32, "third": (w / 2 - 0.32) / 2}[place]
        for spec in specs:
            R = [lab.run(S.corridor(w, y, speed, p), spec, seed=k, max_time=50) for k, p in enumerate(np.linspace(0, 0.8, phases))]
            hits = [c for r in R for c in r["contacts"]]
            print(f"corridor {w:.1f} m, person at y={y:.2f} ({place}) {speed} m/s | {spec[:50]:50s} contact runs {sum(bool(r['contacts']) for r in R)}/{len(R)} approach {[c['approach'] for c in hits]} gap {min(r['gap_m'] for r in R):5.2f} wall {min(r['wall_m'] for r in R):5.2f} | {[r['mode'] for r in R]} time {[r['time_s'] for r in R]} stood {[r['stood_s'] for r in R]} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f} ms95 {max(r['ms_p95'] for r in R):5.1f} max {max(r['ms_max'] for r in R):5.1f}", flush=True)
