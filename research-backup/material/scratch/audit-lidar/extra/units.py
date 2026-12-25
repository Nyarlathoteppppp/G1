"""Silent failure check: per-point time given in the wrong unit. ORIGINAL Flight/solve. SYNTHETIC."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h1']
from harness import *; from syn_ate import al
from scipy.spatial.transform import Rotation
import capture
n='syn_office08'; g=np.load(f'{B}/data/{n}/gt.npz'); orig=capture.Flight.frame
for nm,k in (('ns (correct)',1),('us written as if ns',1e-3),('seconds written as if ns',1e-9)):
    def frame(self,i,k=k):
        f=orig(self,i).copy(); f['time']=f['time']*k; return f
    capture.Flight.frame=frame; a=Flight(f'{B}/data/{n}',6,0.0)
    try: T=solve(a,surfel(),1.236,2600,.18); e,Ra=al(T['t'],g['p']); e=np.linalg.norm(e-g['p'],axis=1); print(f'{nm:26s}: no exception; ATE {100*np.sqrt((e**2).mean()):.2f} cm max {100*e.max():.2f} cm; mean accepted ratio {np.mean(T["diag"][5:,2]/np.maximum(T["diag"][5:,1],1)) if "diag" in T else float("nan"):.3f}')
    except Exception as ex: print(nm,'->',type(ex).__name__,ex)
capture.Flight.frame=orig
