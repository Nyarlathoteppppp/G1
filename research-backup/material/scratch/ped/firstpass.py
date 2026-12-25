import sys, multiprocessing as mp, numpy as np, importlib.util
import realtime.tests.test_people as T
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
def one(job):
    s, before, distance, speed = job
    T.NavigatorConfig = V.make("" if s == "-" else s)
    low, q = T.cross(before, distance, speed)
    return round(low, 3)
if __name__ == "__main__":
    specs = sys.argv[1:]
    B, D, S = (0.5, 0.7, 0.9, 1.1), (0.8, 1.1, 1.4, 1.8, 2.2, 2.6, 3.2), (0.8, 1.2)
    jobs = [(s, b, d, v) for s in specs for b in B for d in D for v in S]
    with mp.get_context("spawn").Pool(4) as pool: rows = dict(zip(jobs, pool.map(one, jobs, chunksize=4)))
    for v in S:
        for b in B:
            for s in specs: print(f"v {v} before {b} {s:16s} " + " ".join(f"{rows[s, b, d, v]:6.2f}" for d in D))
    for s in specs:
        g = np.array([rows[s, b, d, v] for b in B for d in D for v in S]); print(s, "contacts", (g < 0).sum(), "of", len(g), "below 5 cm", (g < 0.05).sum(), "sum of overlaps", round(-g[g < 0].sum(), 2))
