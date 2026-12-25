import sys, numpy as np, importlib.util, multiprocessing as mp
import realtime.tests.test_people as T
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
def one(job):
    s, speed, seed = job
    low, q, said = T.meeting(lambda t, seen: (np.array([5.5 - speed * t, 0.0]), np.array([-speed, 0.0])), (0.0, 0.0, 0.0), (6.0, 0.0), 6.5 / speed, walking=0.0, noise=0.025, seed=seed, config=V.make("" if s == "-" else s)())
    legs = np.zeros(len(said) + 1)
    for k, vy in enumerate(said[:, 1]): legs[k + 1] = legs[k] + (vy - legs[k]) * (1 - np.exp(-0.1 / 0.35))
    side = np.sign(legs[np.abs(legs) > 0.06])
    raw = np.sign(said[np.abs(said[:, 1]) > 0.12, 1])
    return s, speed, seed, low, int((np.diff(side) != 0).sum()), int((np.diff(raw) != 0).sum()), float(np.linalg.norm(np.diff(said, axis=0) * [1, 1, 0.3], axis=1).sum())
if __name__ == "__main__":
    specs = sys.argv[1:]; jobs = [(s, v, k) for s in specs for v in (0.8, 1.2) for k in range(8)]
    with mp.get_context("spawn").Pool(2) as pool: rows = pool.map(one, jobs, chunksize=2)
    for s in specs:
        for v in (0.8, 1.2): print(f"{s:16s} {v}", " ".join(f"{r[3]:5.2f}/{r[4]}/{r[5]}/{r[6]:.1f}" for r in rows if r[0] == s and r[1] == v))
