import pickle, sys
import numpy as np
d=pickle.load(open(sys.argv[1],"rb")); lo,hi,st=float(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4])
print(d["result"], d["start"])
for c in [c for c in d["calls"] if lo<=c["t"]<=hi][::st]:
    p=c["true"]; w=" ".join(f"({k[0][0]:5.1f},{k[0][1]:5.1f}){'*' if np.linalg.norm(k[0]-p[:2])<1.5 else ' '}" for k in c["walkers"])
    print(f"{c['t']:6.2f} at {p[0]:5.2f} {p[1]:5.2f} {p[2]:5.2f} v {c['vtrue'][0]:5.2f} {c['vtrue'][1]:5.2f} plan {c['command'][0]:5.2f} {c['command'][1]:5.2f} {c['command'][2]:5.2f} sent {c['sent'][0]:5.2f} {c['sent'][1]:5.2f} {c['sent'][2]:5.2f} limit {c['limit']:4.2f} contact {c['contact']:4.2f} {c['mode']:8s} n {len(c['moving'])} | {w}")
