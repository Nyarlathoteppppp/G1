import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/thin']
from run import *
a=Flight(f'{B}/data/gt1114',3.5,0.0)
for side in (False,True):
    for sd in (511,512): R,t,c=forward(a,0.868,side,sd); np.savez(f'{B}/out/gt1114_side{int(side)}_{sd}.npz',times=a.centers,Rf=R,tf=t); print('side',side,'seed',sd,'cells',c,flush=True)
