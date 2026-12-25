import numpy as np, sys
from scipy.spatial.transform import Rotation
sys.path.insert(0,sys.argv[4]); np.set_printoptions(precision=4,suppress=True,linewidth=150)
T=np.load(sys.argv[1]); G=np.load(sys.argv[2]); t0=float(sys.argv[3])
def interp(tt,times,R,t):
    i=np.searchsorted(times,tt).clip(1,len(times)-1); w=((tt-times[i-1])/(times[i]-times[i-1])).clip(0,1)
    rv=Rotation.from_matrix(np.einsum('nji,njk->nik',R[i-1],R[i])).as_rotvec()
    return np.einsum('nij,njk->nik',R[i-1],Rotation.from_rotvec(rv*w[:,None]).as_matrix()), t[i-1]*(1-w)[:,None]+t[i]*w[:,None]
qt=G['prism_t']-t0; q=G['prism']; ok=(qt>1)&(qt<320); qt=qt[ok]; q=q[ok]
RL,tL=interp(qt,T['times'],T['Rf'],T['tf']); Rd=Rotation.from_quat(G['dlio_q']).as_matrix(); RD,tD=interp(qt,G['dlio_t']-t0,Rd,G['dlio_p'])
def linfit(RR,tt,target):
    # target = A (R l + t) + b ; alternate A and (l,b)
    A=Rotation.align_vectors(target-target.mean(0),tt-tt.mean(0))[0].as_matrix(); l=np.zeros(3)
    for it in range(50):
        M=np.concatenate([np.einsum('ij,njk->nik',A,RR),np.broadcast_to(np.eye(3),RR.shape)],axis=2).reshape(-1,6); y=(target-tt@A.T).ravel()
        s=np.linalg.lstsq(M,y,rcond=1e-6)[0]; l=s[:3]; b=s[3:]
        X=np.einsum('nij,j->ni',RR,l)+tt; A=Rotation.align_vectors(target-target.mean(0),X-X.mean(0))[0].as_matrix()
    e=np.linalg.norm(X@A.T+(target-X@A.T).mean(0)-target,axis=1); return l,np.sqrt(np.mean(e**2))
print('prism in livox frame',linfit(RL,tL,q)); print('prism in dlio frame',linfit(RD,tD,q)); print('livox origin in dlio frame',linfit(RD,tD,tL)); print('dlio origin in livox frame',linfit(RL,tL,tD))
for l in ([0,0,0],[.1,0,0],[0,.1,0],[.3,0,0]):
    X=RL@np.array(l,float)+tL; A=Rotation.align_vectors(q-q.mean(0),X-X.mean(0))[0].as_matrix(); e=np.linalg.norm(X@A.T+(q-X@A.T).mean(0)-q,axis=1); print('rmse with lever',l,np.sqrt(np.mean(e**2)))
