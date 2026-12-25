"""todo.py OUTDIR SCENE FIRST RUNS JOBS NAME[=spec]...: like variants.py, but only the seeds that are missing; in order of the seeds"""
import json, multiprocessing as mp, sys, importlib.util
from pathlib import Path
from realtime.benchmarks import encounters as E
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
def one(job):
    scene, seed, name, s = job
    return name, E.run(scene, seed, V.make(s))
if __name__ == "__main__":
    out, scene, first, runs, jobs = Path(sys.argv[1]), sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]); out.mkdir(parents=True, exist_ok=True)
    todo = []
    for a in sys.argv[6:]:
        n, s = (a.split("=", 1) + [""])[:2]; f = out / f"{n}_{scene}.jsonl"
        done = {json.loads(l)["seed"] for l in open(f)} if f.exists() else set()
        todo += [(scene, k, n, s) for k in range(first, first + runs) if k not in done]
    todo.sort(key=lambda j: j[1])
    with mp.get_context("spawn").Pool(jobs) as pool:
        for n, r in pool.imap_unordered(one, todo):
            with open(out / f"{n}_{scene}.jsonl", "a") as f: f.write(json.dumps(r) + "\n")
