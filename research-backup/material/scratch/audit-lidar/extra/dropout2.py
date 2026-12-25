"""ORIGINAL solve() with scan gaps, IMU with realistic bias+drift (syn_officebias) and several gap positions. SYNTHETIC."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h1',B+'/extra']
from harness import *; from syn_ate import al
def cut(a,drop):
    k=np.ones(len(a.ts),bool); k[drop]=False; a.index=a.index[k]; a.ts=a.ts[k]; a.centers=a.centers[k]; a.rot=a.rot[k]; a.vel=a.vel[k]; a.loc=a.loc[k]; return k
n='syn_officebias'; g=np.load(f'{B}/data/{n}/gt.npz')
for L in (0,5,10,20,30,50):
    o=[]
    for at in (300,560,900):
        a=Flight(f'{B}/data/{n}',6,0.0); k=cut(a,list(range(at,at+L)))
        try: T=solve(a,surfel(),1.236,2600,.18); e,_=al(T['t'],g['p'][k]); e=np.linalg.norm(e-g['p'][k],axis=1); o.append(f'ATE {100*np.sqrt((e**2).mean()):.1f} max {100*e.max():.1f} cm')
        except Exception as ex: o.append(f'{type(ex).__name__}')
        if L==0: break
    print(f'gap {L/10:.1f} s starting at t=30/56/90 s:',o,flush=True)
