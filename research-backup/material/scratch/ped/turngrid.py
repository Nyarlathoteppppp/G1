"""turngrid.py SPEC...: people who pass 0.7-1.2 m ahead of the walking robot and turn round some metres further on. Contacts by the time the robot has
from the turn until he is back, and how long it takes to get across behind somebody who does not come back."""
import sys, itertools, multiprocessing as mp, numpy as np, importlib.util
import realtime.tests.test_people as T
from realtime.navigation import navigator as N
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
def one(job):
    s, before, distance, speed, turn = job
    T.NavigatorConfig = V.make("" if s == "-" else s)
    if turn is None:
        for sec in np.arange(2.0, 12.1, 0.5):
            low, q = T.cross(before, distance, speed, seconds=sec)
            if q[0] > 0.6: return s, None, sec - distance / speed, low
        return s, None, 12.0, low
    low, q = T.cross(before, distance, speed, turn=turn)
    return s, turn / speed, low, q[0]
if __name__ == "__main__":
    specs = sys.argv[1:]
    jobs = [(s, b, d, v, k * v) for s in specs for b in (0.7, 1.1) for v in (0.8, 1.2) for d in (0.8, 1.4) for k in (1.0, 1.3, 1.6, 1.9, 2.2, 2.5, 2.8, 3.2)]
    jobs += [(s, b, d, v, None) for s in specs for b in (0.7, 1.1) for v in (0.8, 1.2) for d in (0.8, 1.4)]
    with mp.get_context("spawn").Pool(4) as pool: rows = pool.map(one, jobs, chunksize=2)
    for s in specs:
        r = [x[1:] for x in rows if x[0] == s]
        by = {k: [x[1] for x in r if x[0] is not None and abs(x[0] - k) < 0.01] for k in (1.0, 1.3, 1.6, 1.9, 2.2, 2.5, 2.8, 3.2)}
        free = [x[1] for x in r if x[0] is None]
        print(f"{s:44s} contacts by warning [s] " + " ".join(f"{k}:{sum(g < 0 for g in v)}/{len(v)}({np.median(v):.2f})" for k, v in by.items()) + f" | across {np.median(free):.1f} s (max {max(free):.1f}) after he passed", flush=True)
