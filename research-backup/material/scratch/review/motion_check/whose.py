import numpy as np, json, os, time
W = "/home/user/work/"
g, c, k, t = (np.load(W + n + ".npz", allow_pickle=False) for n in ("grid", "color", "keyframes", "things"))
print("stamps grid/color/things", str(g["stamp"]), str(c["stamp"]), str(t["stamp"]), "keyframes", int(g["keyframes"]))
x = c["xyz"]; print("voxels", len(x), "extent", x.min(0).round(2).tolist(), x.max(0).round(2).tolist(), "things", len(t["id"]) if "id" in t.files else t.files[:3])
print("graph", open(W + "graph.json").read())
for n in ("grid.npz", "color.npz", "keyframes.npz", "things.npz", "graph.json"):
    s = os.stat(W + n); print(n, "links", s.st_nlink, "mtime", time.strftime("%H:%M:%S", time.gmtime(s.st_mtime)))
