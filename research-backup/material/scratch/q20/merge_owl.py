"""Takes over the detections of equal views and lists the others."""
import numpy as np, sys
A, B = "/home/user/work/semantic_memory/out", "/home/user/work/semantic_memory/out2"
a, b, o = np.load(f"{A}/views.npz"), np.load(f"{B}/views.npz"), np.load(f"{A}/owlv2.npz")
ia = {int(f): i for i, f in enumerate(a["frame"])}
out = {k: o[k] for k in o.files if not (k.startswith("v") and k[1:].isdigit())}
for i, f in enumerate(b["frame"]):
    if int(f) in ia and f"v{ia[int(f)]}" in o.files:
        out[f"v{i}"] = o[f"v{ia[int(f)]}"]
np.savez(f"{B}/owlv2.npz", **out)
print(len(out), "keys; other keys", [k for k in out if not k[1:].isdigit()], "missing", [i for i in range(len(b["frame"])) if f"v{i}" not in out])
