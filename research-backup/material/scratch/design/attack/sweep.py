"""sweep.py 'SPEC|SPEC' 'python expression that gives a list of (label, function(seed, phase) -> scene)' [seeds] [max_time]"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np, json, time
def main(specs, cases, n=4, max_time=45, begin=5.6):
    rows = []
    for label, f in cases:
        for spec in specs:
            R = [lab.run(f(k, 0.1 * ((k * 7) % 10)), spec, seed=k, max_time=max_time, begin=begin) for k in range(n)]
            hits = [c for r in R for c in r["contacts"]]
            print(f"{label:46s} | {spec[:46]:46s} | contact {sum(bool(r['contacts']) for r in R)}/{n} approach {[c['approach'] for c in hits]} gap {min(r['gap_m'] for r in R):5.2f} wall {min(r['wall_m'] for r in R):5.2f} | arrived {sum(r['mode']=='arrived' for r in R)}/{n} time {np.median([r['time_s'] for r in R]):4.1f} stood {np.mean([r['stood_s'] for r in R]):4.1f} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f} ms95 {max(r['ms_p95'] for r in R):5.1f} max {max(r['ms_max'] for r in R):5.1f}", flush=True)
            rows.append(dict(label=label, spec=spec, rows=R))
    return rows
if __name__ == "__main__":
    main(sys.argv[1].split("|"), eval(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 4, float(sys.argv[4]) if len(sys.argv) > 4 else 45)
