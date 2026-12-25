"""turnlist.py SPEC...: gaps of every case of the grid for the critical warnings, to see which of them are lost"""
import sys, multiprocessing as mp, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/ped")
import turngrid as G
if __name__ == "__main__":
    specs = sys.argv[1:]; K = (1.0, 1.3, 1.6, 1.9, 2.2, 2.5); C = [(b, d, v) for b in (0.7, 1.1) for v in (0.8, 1.2) for d in (0.8, 1.4)]
    jobs = [(s, b, d, v, k * v) for s in specs for b, d, v in C for k in K]
    with mp.get_context("spawn").Pool(4) as pool: rows = pool.map(G.one, jobs, chunksize=2)
    r = {j: x for j, x in zip(jobs, rows)}
    for s in specs:
        print("==", s)
        for b, d, v in C: print(f"  before {b} distance {d} speed {v}: " + " ".join("%5.2f(x%5.2f)" % r[s, b, d, v, k * v][2:] for k in K), flush=True)
