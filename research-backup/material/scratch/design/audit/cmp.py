import json, os, numpy as np
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"
J = lambda p: [json.loads(l) for l in open(p) if l.startswith("{")]
full = {}
for r in J("/tmp/claude-0/s/952302915169/scratchpad/ped/full/blind_crossing_1000.txt"):
    if "seed" in r: full[r["seed"]] = r
print("full: keys", list(next(iter(full.values())).keys()))
def line(name, rows, get):
    t = np.array([get(r)[0] for r in rows]); p = np.array([get(r)[1] for r in rows]); c = np.array([get(r)[2] for r in rows])
    ok = np.array([get(r)[3] for r in rows])
    print(f"{name:9s} runs {len(rows):3d} arrived {ok.sum():3d} | time median {np.median(t[ok]):.1f} mean {t[ok].mean():.1f} p95 {np.percentile(t[ok], 95):.1f} | path mean {p[ok].mean():.2f} | runs with contact after release {c.sum()} = {c.mean():.3f}")
    return {(r["seed"], r.get("noise", 0)): get(r) for r in rows}
gf = lambda r: (r["time_s"] - 1.0, r["path_m"], any(c["t"] > 6.2 and c["what"].startswith("walker") for c in r["collisions"]), r["mode"] == "arrived")
gb = lambda r: (r["time_s"], r["path_m"], min(r["body"]) < 0, r["mode"] == "arrived")
gd = lambda r: (r["time_s"], r["path_m"], min(r["disc"]) < 0, r["mode"] == "arrived")
F = line("full", list(full.values()), gf)
base = [json.loads(l) for l in open("/tmp/claude-0/s/952302915169/scratchpad/ped/e_base_1000.jsonl")]
line("bench old", base, lambda r: (r["time_s"], r["path_m"], any(c["allowed"] for c in r["contacts"]), r["mode"] == "arrived"))
for v in ("bench", "timing", "real", "noghost"):
    f = A + f"ser/{v}_crossing.jsonl"
    if not os.path.exists(f): continue
    R = [json.loads(l) for l in open(f)]
    for z in sorted({r["noise"] for r in R}):
        Z = [r for r in R if r["noise"] == z]
        if len(Z) < 5: continue
        line(f"{v} {z}", Z, gb); n = sum(min(r["disc"]) < 0 for r in Z); P = [q for r in Z for q in r["passes"]]
        print(f"          disc measure {n} | passes {len(P)}, offset 10 25 50 % {np.percentile([q[2] for q in P], [10, 25, 50]).round(2)} | per run: stood {np.mean([r['still'] for r in Z]):.2f} s, planned zero {np.mean([r['planned_zero'] for r in Z]):.2f} s, limit < 0.3 {np.mean([r['slow_limit'] for r in Z]):.2f} s, mean command {np.average([r['cmd'] for r in Z], weights=[r['n'] for r in Z]):.3f}, flips {np.mean([r['flips'] for r in Z]):.1f} | touched: {[(r['seed'], np.array(r['body']).round(2).tolist()) for r in Z if min(r['body']) < 0]}")
        d = np.array([gb(r)[0] - F[(r["seed"], 0)][0] for r in Z if gb(r)[3] and F.get((r["seed"], 0), (0, 0, 0, False))[3]]); print(f"          time minus full, same starts: mean {d.mean():.2f} s, n {len(d)}")
