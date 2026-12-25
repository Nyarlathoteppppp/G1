import sys,numpy as np
np.set_printoptions(precision=3,suppress=True,linewidth=200)
from scipy.spatial.transform import Rotation as Rot
g=np.load(sys.argv[1]); b=np.load(sys.argv[2]); a0=int(sys.argv[3]); Tg,Tb=g['T'],b['T']
A=Tg[a0]@np.linalg.inv(Tb[a0]); Tb=np.einsum('ij,njk->nik',A,Tb)
Rb=b['R']; Rg=g['R']
for k in range(a0,int(sys.argv[4]),int(sys.argv[5])):
    dp=Tb[k,:3,3]-Tg[k,:3,3]; dr=np.degrees(Rot.from_matrix(Tb[k,:3,:3]@Tg[k,:3,:3].T).as_rotvec())
    q=Rb[(Rb[:,0]>=k)&(Rb[:,0]<k+int(sys.argv[5]))]; h=Rg[(Rg[:,0]>=k)&(Rg[:,0]<k+int(sys.argv[5]))]
    s='' 
    if len(q):
        c=q[:,11:17]; T=b['T'][q[:,0].astype(int)]; w=np.einsum('nij,nj->ni',T[:,:3,:3],c[:,:3]); s=f"prof {len(q)} (good {len(h)}) rotaxis {np.abs(w/np.linalg.norm(w,axis=1)[:,None]).mean(0)} move {np.abs(c[:,3:]).mean(0)} e {q[:,5].mean():+.4f}±{q[:,5].std():.4f} sig {q[:,6].mean():.4f} prior {q[:,10].mean():.4f} rise {q[:,1:3].min(1).mean():.1f} spread {q[:,3:5].min(1).mean():.1f} used {int(q[:,9].sum())}"
    print(k,'dp',dp,'rot[deg]',dr,s)
