import json, os, numpy as np, sys
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"; OUT = {1029, 1031}
def boot(a, b=None, n=4000):
    r = np.random.default_rng(0); a = np.asarray(a, float); x = a[r.integers(0, len(a), (n, len(a)))].mean(1); return np.percentile(x, [2.5, 97.5]).round(2)
sets = {}
for v in sys.argv[1:] or ("bench", "timing", "noghost", "real"):
    f = A + f"ser/{v}_crossing.jsonl"
    if not os.path.exists(f): continue
    for name, sel in (("1000-1039", lambda s: s < 1040 and s not in OUT), ("1040-1119", lambda s: s >= 1040)):
        R = [r for r in map(json.loads, open(f)) if sel(r["seed"])]
        if len(R) < 5: continue
        # hit before release: overlap at the very start
        R = [r for r in R if not any(b < 0 and t < 6.6 for b, t in zip(r["disc"], r["t_body"]))]
        n = len(R); t = np.array([r["time_s"] for r in R]) - 6.2; p = np.array([len(r["passes"]) for r in R]); off = [q[2] for r in R for q in r["passes"]]
        hb = [r["seed"] for r in R if min(r["body"][0], r["body"][2]) < 0]; hd = [r["seed"] for r in R if min(r["disc"][0], r["disc"][2]) < 0]; h1 = [r["seed"] for r in R if r["body"][1] < 0]
        print(f"{v:8s} {name} n {n:3d} | not arrived {sum(r['mode'] != 'arrived' for r in R)} | time {t.mean():.1f} {boot(t)} median {np.median(t):.1f} | path {np.mean([r['path_m'] for r in R]):.2f} | passes/run {p.mean():.2f} {boot(p)} | offset 10 25 50 % {np.percentile(off, [10, 25, 50]).round(2)} | planned standing {np.mean([r['planned_zero'] for r in R]):.1f} s, stood {np.mean([r['still'] for r in R]):.1f} s, flips {np.mean([r['flips'] for r in R]):.1f}, mean command {np.average([r['cmd'] for r in R], weights=[r['n'] for r in R]):.3f} | touched by 0/2: outline {len(hb)} {hb}, discs {len(hd)} {hd}; walker 1: {h1}")
        sets[v, name] = {r["seed"]: r for r in R}
for name in ("1000-1039", "1040-1119"):
    for a, b in (("bench", "timing"), ("timing", "noghost"), ("noghost", "real"), ("timing", "real")):
        if (a, name) in sets and (b, name) in sets:
            k = sorted(set(sets[a, name]) & set(sets[b, name])); d = np.array([(sets[b, name][s]["time_s"] - sets[a, name][s]["time_s"], len(sets[b, name][s]["passes"]) - len(sets[a, name][s]["passes"]), sets[b, name][s]["planned_zero"] - sets[a, name][s]["planned_zero"], sets[b, name][s]["path_m"] - sets[a, name][s]["path_m"]) for s in k])
            print(f"{name} {b} minus {a}, n {len(k)}: time {d[:, 0].mean():.2f} {boot(d[:, 0])} median {np.median(d[:, 0]):.1f}, passes {d[:, 1].mean():.2f} {boot(d[:, 1])}, planned standing {d[:, 2].mean():.2f} {boot(d[:, 2])}, path {d[:, 3].mean():.2f} {boot(d[:, 3])}")
