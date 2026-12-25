"""Is the corridor failure caused by the 19 m range cut or by the estimator? SYNTHETIC 62 m featureless corridor, both codes, both ranges."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/rt',B+'/h1',B+'/h2']
from run_rt import *; import surfel2
from scipy.spatial.transform import Rotation
np.set_printoptions(precision=3,suppress=True,linewidth=150)
def orig(n,rmax,seed=511):
    a=Flight(f'{B}/data/{n}',6,0.0); g=np.load(f'{B}/data/{n}/gt.npz'); N=len(a.ts); rng=np.random.default_rng(seed); ref=surfel2.Map(.18); D=np.diag([16+1e-8]*3+[.8+1e-8]*3); R,t,v=a.first_R,np.array([0,0,1.236]),np.zeros(3); Rs=np.zeros((N,3,3)); ts=np.zeros((N,3)); acc=[]
    for i in range(N):
        f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>.38**2)&(d<rmax**2)); s=rng.choice(us,min(2600,len(us)),replace=False)
        if i: dt=a.centers[i]-a.centers[i-1]; R,dv,dp=a.preintegrate(i-1,i,R); R=Rotation.from_matrix(R).as_matrix(); t=t+v*dt+dp; v=v+dv
        prior=t.copy(); xyz,tau=a.compensate(i,f[s],R)
        if i:
            for it in range(6):
                H,b,m,gd,e,_=ref.linearize(xyz+tau[:,None]*(v@R),R,t,.25 if it<2 else .194,(.047,.031,.022)[min(it,2)]); st=np.linalg.solve(H+D,b); R=Rotation.from_rotvec(st[:3]).as_matrix()@R; t=t+st[3:]
                if np.linalg.norm(st[:3])<.00015 and np.linalg.norm(st[3:])<.0004: break
            v=v+(t-prior)/dt*.72; acc.append(gd/len(s))
        else: ref.add(a.compensate(i,f[us],R)[0]@R.T+t)
        if i<10 or a.centers[i]>a.stationary_s-2 or not i%12: ref.add(xyz@R.T+t+tau[:,None]*v)
        Rs[i],ts[i]=R,t
    R0=g['R'][0]@Rs[0].T; e=(ts-ts[0])@R0.T+g['p'][0]-g['p']; return e,np.min(acc[60:])
for rmax in (19,40):
    for sd in (511,512,513): e,m=orig('syn_corr',rmax,sd); print(f'original, points to {rmax} m, seed {sd}: max |x err| {np.abs(e[:,0]).max():6.2f} m, end {e[-1,0]:+.2f} m, lowest accepted ratio {m:.2f}',flush=True)
for rmax in (40.0,19.0,12.0):
    r=report('syn_corr',cfg_fn=lambda c: setattr(c,'max_range',rmax)); l=np.sort(r['loc'][r['k']],1); q=np.percentile(1e3*l[:,-1],[50,95,100]); print(f'realtime LIO, max_range {rmax:.0f} m: max |x err| {r["maxx"]:.2f} m, end {r["endx"]:+.2f} m; worst-direction localizability std p50/p95/max {q[0]:.1f}/{q[1]:.1f}/{q[2]:.1f} mm; ok {100*r["ok"]:.0f}%; normalized_rms p50 {np.median(r["nr"][r["k"]]):.2f}',flush=True)
