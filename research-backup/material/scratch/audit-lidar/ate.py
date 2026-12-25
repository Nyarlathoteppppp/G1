"""ATE vs total station prism. Jointly fits SE3 alignment, lever arm, time offset. usage: traj.npz gt_small.npz scan_t0_abs"""
import sys, numpy as np
from scipy.spatial.transform import Rotation, Slerp
from scipy.interpolate import interp1d
from scipy.optimize import least_squares
def evaluate(times_abs,R,t,qt,q,fix_dt=None):
    def pose(tt):
        i=np.searchsorted(times_abs,tt).clip(1,len(times_abs)-1); w=((tt-times_abs[i-1])/(times_abs[i]-times_abs[i-1])).clip(0,1)
        rv=Rotation.from_matrix(np.einsum('nji,njk->nik',R[i-1],R[i])).as_rotvec()
        RR=np.einsum('nij,njk->nik',R[i-1],Rotation.from_rotvec(rv*w[:,None]).as_matrix())
        return RR, t[i-1]*(1-w)[:,None]+t[i]*w[:,None]
    ok=(qt>times_abs[0]+.5)&(qt<times_abs[-1]-.5); qt=qt[ok]; q=q[ok]
    def model(x):
        RR,tt=pose(qt+x[9]); A=Rotation.from_rotvec(x[:3])
        return A.apply(np.einsum('nij,j->ni',RR,x[6:9])+tt)+x[3:6]
    # initial alignment
    RR,tt=pose(qt); A=Rotation.align_vectors(q-q.mean(0),tt-tt.mean(0))[0]
    x0=np.r_[A.as_rotvec(),q.mean(0)-A.apply(tt.mean(0)),0,0,0,0]
    f=lambda x: np.r_[(model(x)-q).ravel(), 1e-3*x[6:9], 0 if fix_dt is None else 1e3*(x[9]-fix_dt)]
    s=least_squares(f,x0,loss='soft_l1',f_scale=0.03,x_scale='jac'); s=least_squares(f,s.x,loss='soft_l1',f_scale=0.03,x_scale='jac')
    e=np.linalg.norm(model(s.x)-q,axis=1); exy=np.linalg.norm((model(s.x)-q)[:,:2],axis=1); ez=(model(s.x)-q)[:,2]
    return dict(rmse=np.sqrt(np.mean(e**2)),med=np.median(e),p95=np.percentile(e,95),mx=e.max(),rmse_xy=np.sqrt(np.mean(exy**2)),rmse_z=np.sqrt(np.mean(ez**2)),lever=s.x[6:9],dt=s.x[9],n=len(q)),e,qt
if __name__=='__main__':
    np.set_printoptions(precision=4,suppress=True)
    T=np.load(sys.argv[1]); G=np.load(sys.argv[2]); t0=float(sys.argv[3])
    qt=G['prism_t']-t0; q=G['prism']
    for k in ('f','r','c'):
        if 'R'+k not in T: continue
        r,_,_=evaluate(T['times'],T['R'+k],T['t'+k],qt,q); print({'f':'forward ','r':'reverse ','c':'combined'}[k],{a:(np.round(b,4) if not np.isscalar(b) else round(float(b),4)) for a,b in r.items()})
    if len(sys.argv)>4:
        Rd=Rotation.from_quat(G['dlio_q']).as_matrix(); r,_,_=evaluate(G['dlio_t']-t0,Rd,G['dlio_p'],qt,q); print('DLIO(Hesai)',{a:(np.round(b,4) if not np.isscalar(b) else round(float(b),4)) for a,b in r.items()})
