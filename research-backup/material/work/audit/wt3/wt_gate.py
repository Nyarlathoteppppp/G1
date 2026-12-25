"""Independent check of the working-tree LIO (degeneracy handling + velocity update) on the SYNTHETIC audit scenes. 3 seeds."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=['/home/user/work/audit/wt3/out',B,B+'/h1']
from harness import *; from capture import imu_samples; import _core
assert '/wt3/' in _core.__file__
from syn_ate import al
rI=np.array([0.0110,0.02329,-0.04412]); T=np.eye(4); T[:3,3]=-rI; cache={}
def run(n,rmax,leg=None,seed=0,sigma=(.15,.1),levels=3,**kw):
    if n not in cache:
        a=Flight(f'{B}/data/{n}',6,0.0); ns,imu=imu_samples(f'{B}/data/{n}',{}); cache[n]=(np.load(f'{B}/data/{n}/gt.npz'),a,(ns-a.t0)*1e-9,imu)
    g,a,ti,imu=cache[n]; c=_core.LioConfig(); c.T_imu_lidar=T; c.max_range=rmax
    m=c.map; m.levels=levels; c.map=m
    for k,v in kw.items(): setattr(c,k,v)
    rng=np.random.default_rng(seed); L=_core.Lio(c); N=len(a.ts); j=0; P=np.full((N,3),np.nan); RR=np.zeros((N,3,3)); q=np.zeros((N,6)); ok=np.zeros(N,bool)
    pI=g['p']+g['R']@rI; te=a.ts+.1; vg=np.stack([np.interp(te,g['times'],np.gradient(pI[:,k],g['times'])) for k in range(3)],1)
    for i in range(N):
        t0=a.ts[i]; e=min(np.searchsorted(ti,t0+.1,side='right')+1,len(ti))
        if e>j: L.add_imu_batch(np.c_[ti[j:e],imu[j:e]]); j=e
        if leg is not None and i:
            v=g['R'][min(i+1,N-1)].T@vg[i]*leg+rng.normal(0,.05,3); L.add_velocity(t0+.1,v,sigma[0]+sigma[1]*np.linalg.norm(v))
        f=a.frame(i); x=f['xyz']; k=np.einsum('ij,ij->i',x,x)>.01
        if seed: k&=rng.random(len(k))<.9
        r=L.process(t0,t0+.1,np.ascontiguousarray(x[k],np.float32),np.ascontiguousarray(f['time'][k]*1e-9,np.float32)); ok[i]=r.ok and r.levelled
        q[i]=[r.matched/max(1,r.points_match),r.position_sigma,r.information_ratio,r.ignored_directions,r.weak_directions,r.ms_total]
        if r.levelled:
            M=L.pose_at(a.centers[i])
            if M is not None: M=M@T; P[i]=M[:3,3]; RR[i]=M[:3,:3]
    k=np.isfinite(P[:,0])&ok; i0=np.flatnonzero(k)[0]; R0=g['R'][i0]@RR[i0].T; fx=(P[k]-P[i0])@R0.T+g['p'][i0]-g['p'][k]; aa,_=al(P[k],g['p'][k])
    return dict(fx=fx,e=np.linalg.norm(fx,axis=1),q=q[k],ate=np.sqrt((np.linalg.norm(aa-g['p'][k],axis=1)**2).mean()))
if __name__=='__main__':
    np.set_printoptions(precision=2,suppress=True,linewidth=170)
    S=[('syn_corr',12.),('syn_corr',19.),('syn_corr',25.),('syn_corr',40.),('syn_corrdoor',12.),('syn_corrdoor',19.),('syn_floor',40.),('syn_office20',40.),('syn_thick06',40.)]
    V=[('new',{}),('new + legs',dict(leg=1.02)),('new, 1 level',dict(levels=1)),('new, 1 level + legs',dict(levels=1,leg=1.02))]
    for n,rm in S:
        for nm,kw in V:
            R=[run(n,rm,seed=s,**kw) for s in range(3 if n not in('syn_office20','syn_thick06') else 1)]; r=R[0]; q=r['q']
            h=q[:,1]>.6; d=q[:,1]>.1; i=np.argmax(h) if h.any() else -1
            print(f'{n:12s} {rm:2.0f} m {nm:20s} max err m {np.array([x["e"].max() for x in R])} end {np.array([x["e"][-1] for x in R])} ATE cm {100*r["ate"]:.2f} | sigma end {q[-1,1]:.2f} max err/sigma {np.max(r["e"][5:]/np.maximum(q[5:,1],.01)):.1f}; ignored share {np.mean(q[:,3]>0):.2f}; slow(sigma>.1) {d.mean():.2f}'+(f', stop(sigma>.6) at err {r["e"][i]:.2f} m' if h.any() else ', stop never')+f'; ms {np.median(q[:,5]):.2f}',flush=True)
