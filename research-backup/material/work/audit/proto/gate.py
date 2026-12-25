"""Prototype vs. committed realtime LIO in the SYNTHETIC featureless corridor with the range cut so that the end walls are invisible."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; W='/home/user/work/audit/proto'
sys.path[:0]=[W+'/out',B,B+'/h1']
from harness import *; from capture import imu_samples; import _core
assert 'proto' in _core.__file__
from syn_ate import al
from scipy.spatial.transform import Rotation
rI=np.array([0.0110,0.02329,-0.04412]); T=np.eye(4); T[:3,3]=-rI
def run(n,rmax,kappa=0.,leg=None,seed=0,drop=0.0,sleg=0.08):
    g=np.load(f'{B}/data/{n}/gt.npz'); a=Flight(f'{B}/data/{n}',6,0.0); ns,imu=imu_samples(f'{B}/data/{n}',{}); ti=(ns-a.t0)*1e-9
    c=_core.LioConfig(); c.T_imu_lidar=T; c.max_range=rmax; c.degeneracy_kappa=kappa
    rng=np.random.default_rng(seed); L=_core.Lio(c); N=len(a.ts); j=0; P=np.full((N,3),np.nan); RR=np.zeros((N,3,3)); q=np.zeros((N,12)); ok=np.zeros(N,bool)
    pI=g['p']+g['R']@rI; te=a.ts+.1; vg=np.stack([np.interp(te,g['times'],np.gradient(pI[:,k],g['times'])) for k in range(3)],1)
    for i in range(N):
        t0=a.ts[i]; e=min(np.searchsorted(ti,t0+.1,side='right')+1,len(ti))
        if e>j: L.add_imu_batch(np.c_[ti[j:e],imu[j:e]]); j=e
        if leg is not None and i: L.add_velocity(g['R'][min(i+1,N-1)].T@vg[i]*leg+rng.normal(0,.05,3),sleg)
        f=a.frame(i); x=f['xyz']; k=np.einsum('ij,ij->i',x,x)>.01
        if seed: k&=rng.random(len(k))<.9     # other seeds: random 10 % point loss, changes the noise realisation of the map
        r=L.process(t0,t0+.1,np.ascontiguousarray(x[k],np.float32),np.ascontiguousarray(f['time'][k]*1e-9,np.float32)); ok[i]=r.ok and r.levelled
        q[i]=[r.matched/max(1,r.points_match),max(r.localizability),r.hb[0],r.gated,*r.pseudo,*r.true_info,np.sqrt(r.pose_cov[3,3]),r.ms_total]
        if r.levelled:
            M=L.pose_at(a.centers[i])
            if M is not None: M=M@T; P[i]=M[:3,3]; RR[i]=M[:3,:3]
    k=np.isfinite(P[:,0])&ok; i0=np.flatnonzero(k)[0]; R0=g['R'][i0]@RR[i0].T; fx=(P[k]-P[i0])@R0.T+g['p'][i0]-g['p'][k]; al_,_=al(P[k],g['p'][k]); ate=np.sqrt((np.linalg.norm(al_-g['p'][k],axis=1)**2).mean())
    return dict(fx=fx,q=q[k],ate=ate,x=g['p'][k,0])
if __name__=='__main__':
    np.set_printoptions(precision=3,suppress=True,linewidth=170)
    for n in ('syn_corr','syn_corrdoor'):
        for rmax in (12.,19.):
            for nm,kw in (('committed',dict()),('gate k=3',dict(kappa=3.)),('leg only',dict(leg=1.02)),('gate k=3 + leg',dict(kappa=3.,leg=1.02))):
                o=[]
                for sd in range(3):
                    r=run(n,rmax,seed=sd,**kw); q=r['q']; m=(r['x']>12)&(r['x']<38); o.append(np.abs(r['fx'][:,0]).max())
                print(f'{n:13s} rmax {rmax:.0f} {nm:15s} max|x err| m {np.array(o)} | mid corridor (last seed): match ratio min {q[m,0].min():.2f}, loc worst p50/max {1e3*np.median(q[m,1]):.0f}/{1e3*q[m,1].max():.0f} mm, H/B min-eig p5/p50 {np.percentile(q[m,2],5):.2f}/{np.median(q[m,2]):.2f}, gated {q[m,3].mean():.2f}, B_xx {np.median(q[m,4]):.0f}, min eig(H-B) {np.median(q[m,7]):.0f}, sd_x(P) {1e3*np.median(q[m,10]):.0f} mm, ms p50 {np.median(q[:,11]):.2f}',flush=True)
