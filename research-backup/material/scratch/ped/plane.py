"""One planar run, printed. plane.py SCENE SEED FROM TO [STEP]"""
import sys
import numpy as np
from realtime.benchmarks import encounters as E
tr=[]; r=E.run(sys.argv[1], int(sys.argv[2]), trace=tr); print(r)
lo,hi=float(sys.argv[3]),float(sys.argv[4]); st=int(sys.argv[5]) if len(sys.argv)>5 else 1
for c in [c for c in tr if lo<=c["t"]<=hi][::st]:
    q,o=c["q"],c["out"]; d=[(np.linalg.norm(p-q[:2]),i) for i,(p,v) in enumerate(c["people"])]; n,i=min(d); p,v=c["people"][i]
    print(f"{c['t']:6.2f} q {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} {o.mode.value:9s} {str(o.reasons) if hasattr(o,'reasons') else ''} near {i} at {p[0]:5.2f} {p[1]:5.2f} v {v[0]:5.2f} {v[1]:5.2f} d {n:4.2f} tracks {[(round(float(k.position[0]),1),round(float(k.position[1]),1),round(float(np.linalg.norm(k.velocity)),1),k.hits) for k in c['tracks']]}")
