"""Simple fix check: occupied needs voxel hits >= frac of the column's floor hits (evidence ratio) instead of >=4 scans. SYNTHETIC 85 s dwell; also a real 5 cm-high ledge that must stay blocked."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/src',B+'/sim']
from harness import *; from gen import pattern; from scipy.spatial.transform import Rotation
P=pattern(); D=P@Rotation.from_euler('xyz',[np.pi,0.0511,0]).as_matrix().T; H=1.236; E=6; S=surfel()
def cells(sr,led):
    rng=np.random.default_rng(0); g=S.Aggregate(.025)
    for k in range(850):
        d=D[(k*20000+np.arange(20000))%len(D)]; d=d[d[:,2]<-.02]; r=-H/d[:,2]; q=d*r[:,None]
        if led>0: m=(np.abs(q[:,0]-2)<.5)&(np.abs(q[:,1])<.1); r[m]=-(H-led)/d[m,2]
        q=d*(r+rng.normal(0,sr,len(r)))[:,None]; ok=(r<12)&(r>.38); q=q[ok]+[0,0,H]; g.add(np.c_[q,np.zeros(len(q))],k)
    return g.get()
for sr in (.02,.008):
    v=cells(sr,0.05); ce=np.floor((v[:,:2]+E)/.05).astype(int); w=np.all((ce>=0)&(ce<240),1); v=v[w]; p=ce[w,1]*240+ce[w,0]; z=v[:,2]; nf=np.bincount(p[np.abs(z)<=.03],v[np.abs(z)<=.03,4],minlength=57600); fl=np.bincount(p[(np.abs(z)<=.03)&(v[:,5]>=4)],minlength=57600)>=3
    cc=(np.arange(240)+.5)*.05-E; X,Y=np.meshgrid(cc,cc); led=((np.abs(X-2)<.5)&(np.abs(Y)<.1)).ravel(); rr=np.hypot(X,Y).ravel(); ring=(rr>1)&(rr<4)&~led
    for nm,occ in (('>=4 scans (original)',(z>.03)&(z<=1.9)&(v[:,5]>=4)),('>=4 scans and >=10% of column floor hits',(z>.03)&(z<=1.9)&(v[:,5]>=4)&(v[:,4]>=.1*nf[p])),('>=4 scans and >=25%',(z>.03)&(z<=1.9)&(v[:,5]>=4)&(v[:,4]>=.25*nf[p]))):
        o=np.bincount(p[occ],minlength=57600)>0; m=fl&ring; print(f'sigma {sr}: {nm:42s} false obstacles {100*(o&m).sum()/m.sum():.1f}% of floor cells 1-4 m; 5 cm ledge cells still blocked {100*o[led].mean():.0f}%')
