import sys, numpy as np
a, b = np.load(sys.argv[1]), np.load(sys.argv[2])
print("pruned = full table:", np.allclose(b["cmd"][:, :3], b["cmd"][:, 3:]), " | command differs in", int((np.abs(a["cmd"][:, :3] - b["cmd"][:, :3]).max(1) > 1e-6).sum()), "of", len(a["cmd"]))
print("largest difference of the score", np.nanmax(np.abs(a["score"][:, 0] - b["score"][:, 0])), "contact time", np.nanmax(np.abs(np.nan_to_num(a["score"][:, 3], posinf=99) - np.nan_to_num(b["score"][:, 3], posinf=99))))
d = np.abs(a["tab"] - b["tab"]); print("table, per column:", np.round(np.nanmax(d, (0, 1)), 5))
