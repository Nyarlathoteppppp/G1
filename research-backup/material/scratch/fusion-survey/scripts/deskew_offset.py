"""Deskew + LiDAR-IMU time-offset test on public G1 data (HR2-KILO). Gyro-only rotation deskew.
Metric: median distance of a point to the plane through its 20 nearest neighbours in the SAME deskewed scan."""
import sys,os,numpy as np,time
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import rosbag1 as rb
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
D='/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'
name=sys.argv[1];I=np.load(D+name+'.npz')['I'];ti=I[:,0];w=I[:,2:5]
st=ti<ti[0]+5;bias=np.median(w[st],0);w=w-bias;print(name,'gyro bias rad/s',bias.round(5))
# de-jitter IMU stamps: smooth to a locally linear clock
k=np.arange(len(ti));win=401;tl=ti-np.polyval(np.polyfit(k,ti-ti[0],1),k)-ti[0];sm=np.convolve(np.pad(tl,(200,200),'edge'),np.ones(win)/win,'valid');tj=ti-(tl-sm)
def orient(tq,t,w):
    # cumulative rotation from integration (piecewise linear rate), returns Rotation at tq relative to t[0]
    dt=np.diff(t);inc=R.from_rotvec(0.5*(w[1:]+w[:-1])*dt[:,None]);q=[R.identity()]
    for r in inc: q.append(q[-1]*r)
    Q=R.concatenate(q);i=np.clip(np.searchsorted(t,tq,side='right')-1,0,len(t)-2);a=(tq-t[i])/(t[i+1]-t[i]);return Q[i]*R.from_rotvec(inc[i].as_rotvec()*a[:,None])
scans=[]
for tp,ty,tr,b in rb.read(D+name,topics={'/livox/lidar'}):
    ts,tb,p=rb.livox_custom(b);m=(ti>=ts)&(ti<ts+0.1)
    if m.sum()<15: continue
    scans.append((np.linalg.norm(w[m],axis=1).mean(),ts,p))
rate=np.array([s[0] for s in scans]);rng=np.random.default_rng(0)
sel=np.flatnonzero((rate>float(sys.argv[2])))[::int(sys.argv[3])];print('scans used',len(sel),'mean |w|',rate[sel].mean().round(3))
offs=[None]+sorted((np.r_[np.arange(-30,31,5),-2.5,2.5]*1e-3).tolist());res={o:[] for o in offs};cost=[]
for s in sel:
    _,ts,p=scans[s];r=np.sqrt(p['x']**2+p['y']**2+p['z']**2);m=(r>0.5)&(r<15)&((p['tag']&0x0F)==0)
    X=np.c_[p['x'][m],p['y'][m],p['z'][m]].astype('f8');t=ts+p['offset_time'][m]*1e-9;q=rng.choice(len(X),2500,False)
    j=(tj>ts-0.08)&(tj<ts+0.2)
    for o in offs:
        if o is None: Y=X
        else:
            t0=time.perf_counter();Rk=orient(t+o,tj[j],w[j]);Re=orient(np.array([ts+0.1+o]),tj[j],w[j]);Y=(Re.inv()*Rk).apply(X);cost.append(time.perf_counter()-t0)
        T=cKDTree(Y);d,i=T.query(Y[q],k=21);N=Y[i[:,1:]];c=N.mean(1);C=np.einsum('nki,nkj->nij',N-c[:,None],N-c[:,None])/20
        ev,V=np.linalg.eigh(C);e=np.abs(((Y[q]-c)*V[:,:,0]).sum(1));pl=(ev[:,1]>4e-4);res[o].append((np.median(e[pl]),np.percentile(e[pl],90),np.mean(np.sqrt(ev[pl,0])<0.01)))
print('offset_ms  median_mm  p90_mm  share_of_neighbourhoods_with_sigma<1cm')
for o in offs: a=np.mean(res[o],0);print("  %s   %.2f   %.2f   %.3f"%("no deskew" if o is None else '%+5.1f'%(o*1e3),a[0]*1e3,a[1]*1e3,a[2]))
print('python deskew ms per scan',np.median(cost)*1e3)
