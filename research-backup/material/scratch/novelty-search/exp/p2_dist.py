"""SIMULATION: distance-triggered keyframes on a clock-driven gait (same data and conventions as p2_sim.py)."""
import numpy as np
exec(open('/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/p2_sim.py').read().split("segs=[")[0])
rng=np.random.default_rng(1); fc=30.0; dto=0.02; sa=1.0
s=pix(3.0); xy=np.c_[np.zeros(3),np.cumsum(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1))[None].repeat(3,0)][0]
for n,a0,b0 in (('v0.5',6,24),('v0.8',26,40),('v0.3',98,110)):
    print(f'[{n}]  D(m): K, coherent/rms, rms px@20ms, CRLB(dt) ms')
    for D in (0.1,0.2,0.3,0.4,0.5,0.64,0.8):
        r=[]
        for tr in range(30):
            o=rng.uniform(0,1/fc); ti=np.arange(a0+o,b0-0.01,1/fc); fi=np.searchsorted(t,ti); trav=xy[fi]-xy[fi[0]]+rng.uniform(0,D); kf=[]; last=-1e9
            lv=np.floor(trav/D); ix=np.r_[0,np.nonzero(np.diff(lv)>0)[0]+1]; q=s[fi[ix]]; m=q.mean(0); e=q*dto
            S=((q-m)**2).sum(); rms=np.sqrt((e**2).sum(1).mean()); r.append((len(ix),np.linalg.norm(m)*dto/rms,rms,1e3*sa/np.sqrt(S)))
        r=np.median(np.array(r),0); print(f'   {D:4.2f}: {r[0]:4.0f}  {r[1]:.2f}  {r[2]:.2f}  {r[3]:.2f}')
