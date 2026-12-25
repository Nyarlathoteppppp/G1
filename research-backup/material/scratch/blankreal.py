# blankreal.py a b out.json "variant;variant;..." : a real corridor, blinded. Scans of a G1 walk (HR2-KILO long_corridor) keep only what lies on the two
# side walls, floor and ceiling of a straight segment (scan indices a..b of the full run lc_a); the odometry on all points is the reference.
import sys,json; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime import _core
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.config import g1
from realtime.localization.leg_odometry import LegConfig,LegOdometry
from realtime.sensors.bag import BagReplay
O='/tmp/claude-0/s/952302915169/scratchpad/'; BAG='/home/user/data/hr2kilo/long_corridor.bag'; off=0.0087
which=sys.argv[5] if len(sys.argv)>5 else 'all'; band=float(sys.argv[6]) if len(sys.argv)>6 else 0.04
a,b=int(sys.argv[1]),int(sys.argv[2]); d=np.load(O+'lc_a.npz'); T,R=d['T'],d['R']; t=R[:,0]; p=T[:,:3,3]
v=np.linalg.norm(np.gradient(p[:,:2],axis=0),axis=1)/0.1
still=[k for k in range(60,a-20) if v[k-25:k+5].max()<0.12]; i0=(still[-1]-28) if still else 0
i0=max(0,i0)
t0=t[i0]; t1=t[b-1]
# reference corridor frame
x=p[b-1,:2]-p[a,:2]; L=np.linalg.norm(x); x/=L
events=[]; scans=[]
bag=BagReplay(BAG,topics={"/livox/imu":"imu","/livox/lidar":"scan","/g1/joint_state":"joints"})
up=np.asarray(g1.core_config().lio.T_body_imu)[:3,:3]; k=0
with_start=max(0.0,t0-t[0]-1.0)
for e in bag.events(("imu","scan","joints"),with_start,t1-t[0]+3.0):
    if e.kind=="imu": events.append((e.data[0],0,e.data))
    elif e.kind=="joints":
        k+=1
        if k%4==0: events.append((e.data.t,1,(e.data.t,e.data.position.reshape(2,3)@up,e.data.velocity.reshape(2,3)@up)))
    else: events.append((e.data.t_end,2,e.data))
# world points of every scan with the reference pose at its end (motion within the scan: interpolated between neighbours)
from scipy.spatial.transform import Rotation as Rot,Slerp
X=np.asarray(g1.core_config().lio.T_imu_lidar); slerp=Slerp(t,Rot.from_matrix(T[:,:3,:3]))
def world(s):
    q=np.clip(s.t0+off+np.asarray(s.rel_time,float),t[0],t[-1]); g=np.linspace(q.min(),q.max(),12); Rg=slerp(g).as_matrix(); pg=np.stack([np.interp(g,t,p[:,i]) for i in range(3)],1)
    j=np.clip(np.searchsorted(g,q),0,11); w=np.asarray(s.xyz,float)@X[:3,:3].T+X[:3,3]
    return np.einsum('nij,nj->ni',Rg[j],w)+pg[j]
seg=[e[2] for e in events if e[1]==2 and t[a]<=e[2].t_end+off<=t1]
W=np.concatenate([world(s)[::4] for s in seg[::4]]); c=p[a].copy()
def local(w,yaw):
    u=np.array([x[0]*np.cos(yaw)-x[1]*np.sin(yaw),x[0]*np.sin(yaw)+x[1]*np.cos(yaw)]); q=w-c
    return np.column_stack([q[:,0]*u[0]+q[:,1]*u[1],-q[:,0]*u[1]+q[:,1]*u[0],q[:,2]])
def peak(z,lo,hi,h=0.02):
    n,e=np.histogram(z,bins=np.arange(lo,hi,h)); n=np.convolve(n,np.ones(3),'same'); i=int(np.argmax(n)); return n[i],e[i]+h/2
best=max(((sum(peak(local(W,y)[(np.abs(local(W,y)[:,2]-0.0)<0.9),1],*r)[0] for r in ((-3.5,-0.5),(0.5,3.5))),y) for y in np.radians(np.arange(-8,8.1,0.5))))
yaw=best[1]; yaw=max(((sum(peak(local(W,y)[(np.abs(local(W,y)[:,2])<0.9),1],*r)[0] for r in ((-3.5,-0.5),(0.5,3.5))),y) for y in yaw+np.radians(np.arange(-0.6,0.61,0.1))))[1]
Q=local(W,yaw); planes=[]
def fit(axis,lo,hi,m):
    n,z=peak(Q[m,axis],lo,hi); o=[i for i in range(3) if i!=axis]; coef=np.array([0,0,z])
    for w in (0.08,0.05,0.04):
        r=Q[:,axis]-(Q[:,o]@coef[:2]+coef[2]); k=m&(np.abs(r)<w)&(np.abs(Q[:,0])<25)
        coef=np.linalg.lstsq(np.column_stack([Q[k][:,o],np.ones(k.sum())]),Q[k,axis],rcond=None)[0]
    r=Q[:,axis]-(Q[:,o]@coef[:2]+coef[2]); planes.append((axis,o,coef)); return round(float(coef[2]),2),int((np.abs(r)<0.04).sum()),round(float(r[np.abs(r)<0.04].std()*1e3),1)
info={'left':fit(1,0.5,3.5,np.abs(Q[:,2])<0.9),'right':fit(1,-3.5,-0.5,np.abs(Q[:,2])<0.9),'floor':fit(2,-1.7,-0.9,np.abs(Q[:,1])<1.5)}
if (Q[:,2]>0.7).sum()>2000: info['ceiling']=fit(2,0.8,3.5,np.abs(Q[:,1])<1.5)
def on_planes(w):
    q=local(w,yaw); m=np.zeros(len(q),bool)
    for axis,o,coef in (planes if which=='all' else planes[2:3] if which=='floor' else [planes[0],planes[2]]): m|=np.abs(q[:,axis]-(q[:,o]@coef[:2]+coef[2]))<band
    lat=(planes[1][2][2]-0.05<q[:,1])&(q[:,1]<planes[0][2][2]+0.05)
    return m&lat,q
from realtime.sensors.types import LidarScan
import copy
kept=[]
for i,(ts,kind,s) in enumerate(events):
    if kind!=2: continue
    w=world(s); m,q=on_planes(w); inside=t[a]-0.5<=s.t_end+off<=t1+1
    near=(q[:,0]>-12)&(q[:,0]<L+12)&(np.abs(q[:,1])<4)
    keep=m if inside else (m|~near)
    n=copy.copy(s); 
    for f in ('xyz','rel_time','intensity','tag'):
        if getattr(s,f,None) is not None: object.__setattr__(n,f,getattr(s,f)[keep])
    events[i]=(ts,kind,n); 
    if inside: kept.append(keep.mean())
out={'which':which,'band':band,'segment':[a,b],'length':round(float(L),1),'start_index':i0,'planes':info,'kept_share':round(float(np.mean(kept)),2),'runs':[]}
u=np.r_[local(p[b-1:b]+0,yaw)[0]]; u3=(local(c[None]+np.array([[1,0,0.]]),yaw)[0,0],local(c[None]+np.array([[0,1.,0]]),yaw)[0,0])
for spec in sys.argv[4].split(';'):
    legs=spec.startswith('L:'); cfg=g1.core_config().lio; cfg.lidar_time_offset=off
    apply_overrides(cfg,[z for z in spec.removeprefix('L:').split(',') if z]); lio=_core.Lio(cfg); lo=LegOdometry(LegConfig()); gyro=np.zeros(3); bias=np.zeros(3); upv=np.array([0,0,-1.]); pend=[]; last=-np.inf; rec=[]
    for ts,kind,s in events:
        if kind==0: lio.add_imu_batch(s[None]); gyro=s[1:4]; last=s[0]
        elif kind==1 and legs: lo.push(s[0],s[1],s[2],gyro-bias,upv)
        elif kind==2: pend.append(s)
        while pend and last>=pend[0].t_end+off:
            s_=pend.pop(0)
            if legs and (g:=lo.velocity(s_.t_end+off)) is not None: lio.add_velocity(*g)
            r=lio.process(s_.t0,s_.t_end,s_.xyz,s_.rel_time)
            if r.ok:
                E=np.asarray(r.T_world_imu); bias=np.asarray(r.gyro_bias); upv=E[2,:3]; rec.append((r.t,E,r.information_ratio,r.kept_information,r.ignored_directions,r.position_sigma,getattr(r,'profiles',0),getattr(r,'profiles_used',0),r.matched,getattr(r,'disputed',0)))
    tt=np.array([q[0] for q in rec]); i=int(np.searchsorted(tt,t[a]-1e-3)); j=min(len(tt)-1,int(np.searchsorted(tt,t1-1e-3)))
    ref=lambda k: T[int(np.argmin(np.abs(t-tt[k])))]
    A=ref(i)@np.linalg.inv(rec[i][1]); e=np.array([(A@rec[k][1])[:3,3]-ref(k)[:3,3] for k in range(i,j+1)]); ex=e[:,0]*u3[0]+e[:,1]*u3[1]
    q=np.array([[*r_[2:]] for r_ in rec[i:j+1]],float)
    out['runs'].append({'method':spec,'along_end':round(float(ex[-1]),3),'along_max':round(float(np.abs(ex).max()),3),'other_max':round(float(np.linalg.norm(np.column_stack([e[:,0]-ex*u3[0],e[:,1]-ex*u3[1],e[:,2]]),axis=1).max()),3),'ratio_p5_50_95':np.percentile(q[:,0],[5,50,95]).round(2).tolist(),'kept_p50':round(float(np.median(q[:,1])),2),'ignored':round(float((q[:,2]>0).mean()),2),'profiles':[int(q[:,4].sum()),int(q[:,5].sum())],'sigma_end':round(float(q[-1,3]),3),'matched':int(np.median(q[:,6])),'disputed':int(q[:,7].sum())})
    print(json.dumps(out['runs'][-1]),flush=True)
json.dump(out,open(sys.argv[3],'w')); print(json.dumps({k:v for k,v in out.items() if k!='runs'}))
