import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from online import *

name, start, stop = "run", 0.0, 40.0
if len(sys.argv) > 1:
    name, start, stop = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
imu, ia, scans, sa = rebase(name)
ref = replay(imu, ia, scans, sa, start, stop)
print(f"{'case':34s} {'scans':>5s} {'not ok':>6s} {'distort':>7s} {'gap>0.1':>7s} {'reject':>6s} | end error m deg | max m deg")


def show(what, r):
    e = compare(r, ref)
    lev = [p for p in r if p[6]]
    print(f"{what:34s} {len(lev):5d} {sum(not p[2] for p in lev):6d} {sum(p[3] for p in lev):7d} {sum(p[5] > 0.1 for p in lev):7d} {sum(p[4] for p in lev):6d} | "
          f"{e[-10:, 1].max():.3f} {e[-10:, 2].max():.2f} | {e[:, 1].max():.3f} {e[:, 2].max():.2f}", flush=True)


show("as recorded", ref)
rng = np.random.default_rng(0)
for ms in (20, 50, 100, 150, 200, 300):                 # bursts: everything is delivered at multiples of `ms`
    b = np.ceil(ia / (ms / 1e3)) * ms / 1e3
    show(f"bursts of {ms} ms", replay(imu, b, scans, sa, start, stop))
for ms in (20, 40, 60, 80, 100, 150):
    show(f"late by {ms} ms", replay(imu, ia + ms / 1e3, scans, sa, start, stop))
for p in (0.01, 0.05, 0.2):
    m = rng.random(len(imu)) >= p
    show(f"{p:.0%} lost", replay(imu[m], ia[m], scans, sa, start, stop))
for n in (5, 10, 20):                                      # blocks of n samples lost, 1 % of the time
    m = np.repeat(rng.random(len(imu) // n + 1) >= 0.02, n)[:len(imu)]
    show(f"2% of blocks of {n} lost", replay(imu[m], ia[m], scans, sa, start, stop))
i = imu.copy(); k = rng.random(len(imu)) < 0.05; k[-1] = False
idx = np.arange(len(imu)); s = np.flatnonzero(k); idx[s], idx[s + 1] = s + 1, s
show("5% swapped", replay(imu[idx], ia, scans, sa, start, stop))
d = np.sort(np.concatenate([np.arange(len(imu)), s]))
show("5% twice", replay(imu[d], ia[d], scans, sa, start, stop))
# bursts and lost scans
for ms, share in ((100, 0.1), (150, 0.1), (200, 0.1), (200, 0.3)):
    b = np.ceil(ia / (ms / 1e3)) * ms / 1e3
    drop = set(np.flatnonzero(rng.random(len(scans)) < share).tolist())
    show(f"bursts of {ms} ms, {share:.0%} scans lost", replay(imu, b, scans, sa, start, stop, drop=drop))
