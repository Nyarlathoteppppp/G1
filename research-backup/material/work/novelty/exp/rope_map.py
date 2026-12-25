"""PUBLIC REAL data: GrandTour 2024-11-11-16-14-23, ANYmal quadruped, inverted MID-360, museum rope barriers ~0.55 m. NOT a G1.
Replays the current LocalMap (5 cm cells, working tree of 2026-12-23) plus a patched private build. Share of scans in which a rope / solid point is an OBSTACLE cell within +-10 cm."""
import sys, time, numpy as np
S='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'; I='/home/user/work/novelty/src/inst'
sys.path[:0]=[I,'/home/user/G1',S]; import realtime; realtime.__path__.append('/home/user/G1/realtime')
from realtime import _core; assert _core.__file__.startswith(I), _core.__file__
from rd import Mission
H=0.924; z=np.load(S+'/e3_refs.npz'); X={k:z[k] for k in ('rope','control')}; b=np.array([.9,1.5,2,2.5,3,4])
V={'default':{},'obstacle_hold=2':dict(obstacle_hold=2.0),'patched, hold 1 s':dict(obstacle_hold=1.0,keep_confirmed=True),'patched, hold 2 s':dict(obstacle_hold=2.0,keep_confirmed=True),'patched, hold 5 s':dict(obstacle_hold=5.0,keep_confirmed=True),'miss=-0.10 + hold 2 + patched':dict(miss=-.10,obstacle_hold=2.0,keep_confirmed=True)}
for name,kw in V.items():
    c=_core.LocalMapConfig(); [setattr(c,k,v) for k,v in kw.items()]; m=_core.LocalMap(c); M=Mission('HAUS-1'); rec={k:[] for k in X}; ms=[]; near=[]; t0=None
    for i,T,w in M.scans(rmin=0.7,rmax=12.0):
        o=T[:3,3].copy(); f=o-[0,0,H]; t0=M.ts[i] if t0 is None else t0
        if len(ms)<5: m.assume_free(f[0],f[1],0.9,f[2])
        st=m.update(float(M.ts[i]-t0),np.ascontiguousarray(w.astype(np.float32)),o,f); ms.append(st.ms_total); s=np.asarray(m.state); g=np.asarray(m.grid_origin); ob=s==2
        cy,cx=((o[:2]-g)/c.cell).astype(int)[::-1]; r=int(2.0/c.cell); near.append(ob[cy-r:cy+r,cx-r:cx+r].sum())
        for lab,P in X.items():
            R=np.linalg.norm(P-o,axis=1); v=np.flatnonzero((R>.9)&(R<4)); ij=np.floor((P[v,:2]-g)/c.cell).astype(int); ok=((ij>=2)&(ij<s.shape[0]-2)).all(1); v=v[ok]; ij=ij[ok]
            n=np.zeros(len(v),bool)
            for a in range(-2,3):
                for d in range(-2,3): n|=ob[ij[:,1]+a,ij[:,0]+d]
            rec[lab].append(np.c_[R[v],n,s[ij[:,1],ij[:,0]]==1])
    out=[]
    for lab in rec:
        r=np.concatenate(rec[lab]); q=lambda k:' '.join(f'{r[(r[:,0]>=x)&(r[:,0]<y),k].mean():.2f}' for x,y in zip(b[:-1],b[1:])); fr=(r[:,1]==0)&(r[:,2]==1); r[:,2]=fr
        out.append(f'{lab}: obstacle [{q(1)}] free [{q(2)}]')
    print(f'== {name}: '+' | '.join(out)+f' | obstacle cells within 2 m mean {np.mean(near):.0f} | ms p50/p95 {np.percentile(ms,50):.1f}/{np.percentile(ms,95):.1f}',flush=True)
