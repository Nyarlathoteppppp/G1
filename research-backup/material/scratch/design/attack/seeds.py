"""seeds.py scene first count 'SPEC|SPEC' [out.jsonl]   or   seeds.py scene s1,s2,... - 'SPEC|SPEC'"""
import sys, json, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, numpy as np
scene, a, n, specs = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4].split("|"); out = sys.argv[5] if len(sys.argv) > 5 else None
S = [int(v) for v in a.split(",")] if n == "-" else range(int(a), int(a) + int(n))
t0 = time.time()
for spec in specs:
    R = []
    for s in S:
        if time.time() - t0 > 112: print("stopped at", s); break
        r = lab.run(scene, spec, seed=s, max_time=75); R.append(r)
        if out: open(out, "a").write(json.dumps({**r, "scene": scene}) + "\n")
    if not R: continue
    c = [r for r in R if r["contacts"]]
    print(f"{scene} {spec[:90]:90s} runs {len(R)} contact {len(c)} {[(r['seed'], r['contacts'][0]['t'], r['contacts'][0]['approach']) for r in c]} arrived {sum(r['mode']=='arrived' for r in R)} median time {np.median([r['time_s'] for r in R]):.1f} mean {np.mean([r['time_s'] for r in R]):.1f} gap p5 {np.percentile([r['gap_m'] for r in R],5):.2f} jumps/s {np.mean([r['jumps_per_s'] for r in R]):.2f} stood {np.mean([r['stood_s'] for r in R]):.1f} ms95 {np.median([r['ms_p95'] for r in R]):.1f} max {max(r['ms_max'] for r in R):.1f}", flush=True)
