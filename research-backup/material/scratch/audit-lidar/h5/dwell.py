"""H5. SYNTHETIC flat floor, robot standing still, MID-360 pattern, inverted at 1.236 m. ORIGINAL Aggregate(2.5 cm, support>=4) and grid_from_points()."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/src',B+'/sim']
from harness import *; from edge_plan import grid_from_points; from gen import pattern
from scipy.spatial.transform import Rotation
np.set_printoptions(precision=1,suppress=True,linewidth=170)
P=pattern(); Rm=Rotation.from_euler('xyz',[np.pi,0.0511,0]).as_matrix(); D=(P@Rm.T); H=1.236; EXT=6; b=[-EXT*1000,-EXT*1000,EXT*1000,EXT*1000]
marks=[4,10,30,100,300,850]; rings=((1,2),(2,3),(3,4),(4,6)); S=surfel()
c=(np.arange(2*EXT*20)+.5)*.05-EXT; X,Y=np.meshgrid(c,c); R=np.hypot(X,Y)
def run(sr,sa,tilt=0.0,nmin=4,frames=850,seed=0):
    rng=np.random.default_rng(seed); g=S.Aggregate(.025); out={}; T=Rotation.from_euler('y',np.radians(tilt)).as_matrix()
    for k in range(frames):
        d=D[(k*20000+np.arange(20000))%len(D)]; e=d+rng.normal(0,np.radians(sa),d.shape); e/=np.linalg.norm(e,axis=1)[:,None]; dn=e[:,2]<-.02; r=-H/e[dn,2]; q=d[dn]*(r+rng.normal(0,sr,dn.sum()))[:,None]; ok=(r<12)&(r>.38); q=q[ok]@T.T+[0,0,H]; g.add(np.c_[q,np.zeros(len(q))],k)
        if k+1 in marks:
            a=g.get(); a=a[a[:,5]>=nmin]; G=grid_from_points(a[:,:3],'m',b); m=np.array([[int(ch) for ch in row] for row in G['ground']],bool); cel=np.floor((a[:,:2]+EXT)/.05).astype(int); w=np.all((cel>=0)&(cel<m.shape[1]),1); pos=cel[w,1]*m.shape[1]+cel[w,0]; z=a[w,2]; fl=(np.bincount(pos[np.abs(z)<=.03],minlength=m.size)>=3).reshape(m.shape); oc=(np.bincount(pos[(z>.03)&(z<=1.9)],minlength=m.size)>0).reshape(m.shape)
            out[k+1]=[(100*(fl&oc&(R>=lo)&(R<hi)).sum()/max((fl&(R>=lo)&(R<hi)).sum(),1),100*(fl&(R>=lo)&(R<hi)).sum()/((R>=lo)&(R<hi)).sum()) for lo,hi in rings]
    return out
print('false-obstacle share of floor cells (%) by ring',rings,'| floor observed (%)')
for nm,sr,sa,tl in (('sigma_r 3.0 cm',.03,.15,0),('sigma_r 2.0 cm',.02,.10,0),('sigma_r 0.8 cm',.008,.05,0),('sigma_r 0.8 cm, map tilted 0.3 deg',.008,.05,.3),('sigma_r 0.8 cm, map tilted 0.9 deg',.008,.05,.9)):
    o=run(sr,sa,tl); print(nm)
    for k in marks: print(f'   {k:4d} frames ({k/10:5.1f} s):  false',np.array([x[0] for x in o[k]]),' seen',np.array([x[1] for x in o[k]]))
