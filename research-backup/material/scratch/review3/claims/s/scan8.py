import sys, multiprocessing as mp, numpy as np
import realtime.tests.test_people as T
def one(j):
    d, v, k = j; low, q = T.cross(0.8, d, v, turn=k * v); return low
if __name__ == "__main__":
    J = [(d, v, k) for d in (0.8, 1.1, 1.4) for v in (0.8, 1.0, 1.2) for k in (1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2)]
    with mp.get_context("spawn").Pool(1) as pool: r = dict(zip(J, pool.map(one, J, chunksize=2)))
    for d in (0.8, 1.1, 1.4):
        for v in (0.8, 1.0, 1.2): print(f"distance {d} speed {v}: " + " ".join(f"{r[d, v, k]:6.2f}" for k in (1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2)))
    g = np.array(list(r.values())); print("contacts", (g < 0).sum(), "deeper than 5 cm", (g < -0.05).sum(), "of", len(g))
