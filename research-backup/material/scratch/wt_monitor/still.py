import pickle, sys, zlib
import numpy as np
from realtime.runtime.messages import ScanPacket
f = open(sys.argv[1], "rb"); rows = []
while True:
    try: e = pickle.load(f)
    except EOFError: break
    if e[0] == "packet": rows.append(ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8)).trajectory.copy())
r = np.concatenate(rows)
v, w = np.linalg.norm(r[:, 8:11], axis=1), np.linalg.norm(r[:, 11:14], axis=1)
t = r[:, 0]
print("columns ok", r.shape, "dt", np.median(np.diff(t)))
for a in np.arange(0, t[-1], 1.0):
    m = (t >= a) & (t < a + 1)
    if m.sum() < 5: continue
    p = r[m, 5:8]
    moved = np.linalg.norm(p[-1] - p[0])
    print(f"{a:5.0f} v p50 {np.median(v[m]):.3f} max {v[m].max():.3f}  w p50 {np.median(w[m]):.3f} max {w[m].max():.3f} moved {moved:.3f}", "STILL" if v[m].max() < 0.05 and w[m].max() < 0.05 else "")
