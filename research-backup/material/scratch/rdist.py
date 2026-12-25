import numpy as np,sys
O='/tmp/claude-0/s/952302915169/scratchpad/'
for f in ('lc_a','lc_a0'):
    R=np.load(O+f+'.npz')['R']; r=R[50:,13]; ok=R[50:,1]>0
    print(f,'ratio p0.1 p1 p5 p25 p50',np.percentile(r[ok],[0.1,1,5,25,50]).round(1),'share <1.5 <2.5 <4 <8 <20',[(r[ok]<x).mean().round(4) for x in (1.5,2.5,4,8,20)])
