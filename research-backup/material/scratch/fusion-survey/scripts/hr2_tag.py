import sys,os,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import rosbag1 as rb
from scipy.spatial import cKDTree
D='/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'
for name in ('spin.bag','run.bag'):
    I=np.load(D+name+'.npz')['I'];t=I[:,0];wn=np.linalg.norm(I[:,2:5],axis=1)
    b=np.median(I[t<t[0]+0.5,2:5],0);w2=np.linalg.norm(I[:,2:5]-b,axis=1)
    k=np.argmax(np.convolve(w2>0.06,np.ones(5),'same')>=3);print(name,'static until %.2f s'%(t[k]-t[0]))
    P=[];T=[]
    for tp,ty,tr,bb in rb.read(D+name,topics={'/livox/lidar'}):
        ts,tb,p=rb.livox_custom(bb)
        if ts+0.1>t[k] or len(P)>=15: break
        r=np.sqrt(p['x']**2+p['y']**2+p['z']**2);m=r>0.3
        P.append(np.c_[p['x'][m],p['y'][m],p['z'][m]].astype('f8'));T.append(p['tag'][m])
    if len(P)<3: print('too few static scans',len(P));continue
    X=np.concatenate(P);T=np.concatenate(T);R=np.linalg.norm(X,axis=1);print('scans',len(P),'points',len(X))
    good=T==0;tree=cKDTree(X[good])
    def resid(Q,skip):
        d,i=tree.query(Q,k=21 if skip else 20);i=i[:,1:] if skip else i;d=d[:,1:] if skip else d
        N=X[good][i];c=N.mean(1);C=np.einsum('nki,nkj->nij',N-c[:,None],N-c[:,None])/N.shape[1]
        ev,V=np.linalg.eigh(C);n=V[:,:,0];return np.abs(((Q-c)*n).sum(1)),d[:,0],np.sqrt(ev[:,0]),np.sqrt(ev[:,1])
    rng=np.random.default_rng(0)
    for lab,m in(('tag=0',good),('adhesion bit0-1=1',(T&3)==1),('adhesion bit0-1=2',(T&3)==2),('dust bit2-3!=0',(T&12)!=0),('other bit4-5!=0',(T&48)!=0)):
        idx=np.flatnonzero(m)
        if len(idx)<20: print(lab,'n',len(idx));continue
        if len(idx)>20000: idx=rng.choice(idx,20000,False)
        e,d0,s0,s1=resid(X[idx],lab=='tag=0');planar=(s1>0.01)&(s0<0.03)
        print(f'{lab:20s} n={m.sum():7d} range med {np.median(R[idx]):.2f} m | point-to-local-plane med {np.median(e)*1e3:.1f} mm p90 {np.percentile(e,90)*1e3:.1f} mm | NN dist med {np.median(d0)*1e3:.1f} mm p90 {np.percentile(d0,90)*1e3:.1f} mm | >10 cm off plane {np.mean(e>0.1):.3f}')
