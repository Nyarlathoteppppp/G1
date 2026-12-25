"""Planar bench with changed settings. variants.py SCENE RUNS FIRST JOBS OUTDIR NAME[=key:value,key:value]...
Keys of the local planner are given as they are, those of the navigator with a leading n."""
import json, multiprocessing as mp, sys
from pathlib import Path
from realtime.benchmarks import encounters as E
from realtime.navigation.navigator import NavigatorConfig

def make(spec):
    def f():
        c = NavigatorConfig()
        for kv in filter(None, spec.split(",")):
            k, v = kv.split(":"); o, k = (c, k[2:]) if k.startswith("n.") else (c.local, k)
            assert hasattr(o, k), k
            setattr(o, k, type(getattr(o, k))(float(v)))
        return c
    return f

def one(job):
    scene, seed, name, spec = job
    return name, E.run(scene, seed, make(spec))

if __name__ == "__main__":
    scene, runs, first, jobs, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), Path(sys.argv[5])
    specs = [(a.split("=", 1) + [""])[:2] for a in sys.argv[6:]]
    rows = {n: [] for n, _ in specs}
    with mp.get_context("spawn").Pool(jobs) as pool:
        for name, r in pool.imap_unordered(one, [(scene, first + k, n, s) for k in range(runs) for n, s in specs]):
            rows[name].append(r)
            with open(out / f"{name}_{scene}.jsonl", "a") as f: f.write(json.dumps(r) + "\n")
    for n, _ in specs: print(n, json.dumps(E.summary(rows[n])), flush=True)
