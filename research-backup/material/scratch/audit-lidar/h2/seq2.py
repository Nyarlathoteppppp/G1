"""H2-C. ESKF + noise-aware degeneracy gating (H v = mu B v, keep mu>kappa). Optional emulated leg-odometry velocity. SYNTHETIC."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
from harness import *; import surfel3
from seq import rotm,rotv,skew,G,align_err
from scipy.spatial.transform import Rotation
def gate(H,Bm,b,bb,kappa,debias=True):
    L=np.linalg.cholesky(Bm+np.diag([1e-6]*6)); Li=np.linalg.inv(L); mu,V=np.linalg.eigh(Li@H@Li.T); keep=mu>kappa; W=L@V
    Hu=(W[:,keep]*(mu[keep]-(1 if debias else 0)))@W[:,keep].T; y=V.T@Li@(b+(bb if debias else 0)); bu=W[:,keep]@y[keep]; return Hu,bu,mu
def forward(a,height,kappa=3.0,leg=None,npoints=2600,vsize=0.18,sig=0.0316,s_th=5e-4,s_v=0.03,s_p=0.002,seed=511,s_leg=0.08):
    n=len(a.ts); rng=np.random.default_rng(seed); ref=surfel3.Map(vsize); Rs=np.zeros((n,3,3)); ts=np.zeros((n,3)); vs=np.zeros((n,3)); mus=np.zeros((n,6)); sd=np.zeros((n,9))
    R,t,v=a.first_R,np.array([0,0,float(height)]),np.zeros(3); P=np.diag([1e-4**2]*3+[1e-3**2]*3+[0.01**2]*3); Q=np.diag([s_th**2]*3+[s_p**2]*3+[s_v**2]*3)
    for i in range(n):
        f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>0.38**2)&(d<19**2)); s=rng.choice(us,min(npoints,len(us)),replace=False)
        if i:
            dt=a.centers[i]-a.centers[i-1]; R,dv,dp=a.preintegrate(i-1,i,R); R=Rotation.from_matrix(R).as_matrix(); t=t+v*dt+dp; v=v+dv
            F=np.eye(9); F[3:6,6:9]=np.eye(3)*dt; F[6:9,0:3]=-skew(dv+G*dt); F[3:6,0:3]=-skew(dp+.5*G*dt*dt); P=F@P@F.T+Q
            if leg is not None:                       # body-frame velocity measurement
                Hm=np.zeros((3,9)); vm=R@leg[i]; Hm[:,6:9]=np.eye(3); Hm[:,0:3]=skew(vm); Sg=Hm@P@Hm.T+np.eye(3)*s_leg**2; K=P@Hm.T@np.linalg.inv(Sg); dx=K@(vm-v); R=rotm(dx[:3])@R; t=t+dx[3:6]; v=v+dx[6:]; P=(np.eye(9)-K@Hm)@P; P=.5*(P+P.T)
        t0,R0,v0=t.copy(),R.copy(),v.copy(); xyz,tau=a.compensate(i,f[s],R)
        if i:
            Pi=np.linalg.inv(P)
            for it in range(6):
                q=xyz+tau[:,None]*(v@R); H,b,m,g,e,ws,Bm,bb=ref.linearize_deb(q,R,t,0.25 if it<2 else 0.194,(0.047,0.031,0.022)[min(it,2)]); Hu,bu,mu=gate(H,Bm,b,bb,kappa)
                A=Pi.copy(); A[:6,:6]+=Hu/sig**2; r=-Pi@np.r_[rotv(R@R0.T),t-t0,v-v0]; r[:6]+=bu/sig**2; x=np.linalg.solve(A,r); R=rotm(x[:3])@R; t=t+x[3:6]; v=v+x[6:]
                if np.linalg.norm(x[:3])<0.00015 and np.linalg.norm(x[3:6])<0.0004: break
            P=np.linalg.inv(A); P=.5*(P+P.T); mus[i]=mu; sd[i]=np.sqrt(np.diag(P))
        else: ref.add(a.compensate(i,f[us],R)[0]@R.T+t)
        if i<10 or a.centers[i]>a.stationary_s-2 or not i%12: ref.add(xyz@R.T+t+tau[:,None]*v)
        Rs[i],ts[i],vs[i]=R,t,v
    return dict(times=a.centers,Rf=Rs,tf=ts,vf=vs,mus=mus,sd=sd)
if __name__=='__main__':
    np.set_printoptions(precision=2,suppress=True,linewidth=170)
    for sc in ('corr','corrdoor'):
        data=f'{B}/data/syn_{sc}'; a=Flight(data,6,0.0); g=np.load(data+'/gt.npz'); rng=np.random.default_rng(3)
        vt=np.gradient(g['p'],g['times'],axis=0); vb=np.einsum('nji,nj->ni',g['R'],vt)*1.02+rng.normal(0,.05,vt.shape)
        for nm,leg in (('gated ESKF, IMU only',None),('gated ESKF + leg velocity (2% scale, 5 cm/s noise)',vb)):
            T=forward(a,1.236,leg=leg); e,ang=align_err(T,g); k=np.arange(60,666,55); np.savez(f'{B}/out/h2c_{sc}_{"leg" if leg is not None else "imu"}.npz',**T)
            print(sc,'|',nm,'| final err',e[-1],' max|ex| %.2f  rmse %.3f  max ang %.2f deg'%(np.abs(e[:,0]).max(),np.sqrt((e**2).sum(1).mean()),ang.max())); print('   err x',e[k,0]); print('   min mu',T['mus'][k].min(1)); print('   sd x ',T['sd'][k,3])
