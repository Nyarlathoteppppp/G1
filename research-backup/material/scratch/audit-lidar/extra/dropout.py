"""ORIGINAL solve() with missing scans / a kidnapped robot, and aggregate() CPU cost. SYNTHETIC."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h1']
from harness import *; from syn_ate import al; import time
n='syn_office08'; g=np.load(f'{B}/data/{n}/gt.npz')
def cut(a,drop):
    k=np.ones(len(a.ts),bool); k[drop]=False; a.index=a.index[k]; a.ts=a.ts[k]; a.centers=a.centers[k]; a.rot=a.rot[k]; a.vel=a.vel[k]; a.loc=a.loc[k]; return k
for nm,dr in (('no dropout',[]),('0.5 s gap while walking',range(300,305)),('1 s gap',range(300,310)),('2 s gap',range(300,320)),('5 s gap',range(300,350)),('10 s gap',range(300,400))):
    a=Flight(f'{B}/data/{n}',6,0.0); k=cut(a,list(dr)); 
    try:
        T=solve(a,surfel(),1.236,2600,.18); e,_=al(T['t'],g['p'][k]); e=np.linalg.norm(e-g['p'][k],axis=1); print(f'{nm:26s}: ATE {100*np.sqrt((e**2).mean()):.2f} cm max {100*e.max():.2f} cm')
    except Exception as ex: print(f'{nm:26s}: {type(ex).__name__}: {ex}')
a=Flight(f'{B}/data/{n}',6,0.0); T=np.load(f'{B}/out/{n}_traj.npz'); c=time.process_time(); r=aggregate(a,surfel(),dict(R=T['Rf'],t=T['tf'],v=T['vf']),.025,4); d=time.process_time()-c; print(f'aggregate(): {1e3*d/len(a.ts):.1f} ms CPU per 20k-point scan, voxels all {r[2]}, support>=4 {len(r[0])}')
