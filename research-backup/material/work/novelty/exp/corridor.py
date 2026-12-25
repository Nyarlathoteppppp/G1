"""SIMULATION ONLY (analytic motion with gait-like sway, simulated MID-360 and IMU of realtime/simulation). Does our degeneracy signal fire?
Straight featureless corridor 2.4 x 2.7 m, end walls beyond LiDAR range. Reported: true along-corridor error, supervisor input position_sigma, match ratio."""
import sys, numpy as np
sys.path.insert(0,'/home/user/G1')
from realtime import _core
from realtime.config import g1
from realtime.simulation.sensors import Mid360, ImuModel, PoseHistory
from realtime.simulation.world import World
from realtime.geometry import rot
def run(kind,sig,seed,T=24.0,v=0.5,still=4.0):
    w=World(); L=90.0; w.floor(-L,-1.5,L,1.5); w.box(-L,-1.5,2.7,L,1.5,2.8)
    if kind=='featureless': w.wall(-L,1.2,L,1.2); w.wall(-L,-1.2,L,-1.2)
    else:                                                       # door niches 0.9 m wide, 12 cm deep every 6 m
        x=-L
        while x<L: w.wall(x,1.2,x+5.1,1.2); w.wall(x+5.1,1.32,x+6,1.32); w.wall(x+3,-1.2,x+8.1,-1.2); w.wall(x+8.1,-1.32,x+9,-1.32); x+=6
        w.wall(-L,-1.2,-L+3,-1.2)
    scene,_=w.scene(); rng=np.random.default_rng(seed); lidar=Mid360(rng,range_sigma=sig); imu=ImuModel(rng); lio=_core.Lio(g1.core_config().lio); h=PoseHistory(seconds=0.6,dt=0.0025)
    z0=1.2; dt=0.0025
    def pose(t):
        s=max(0,t-still); r=min(1,s/1.0); x=v*(s-0.5 if s>1 else s*s/2) ; f=2*np.pi*1.6
        R=rot('z',0.03*r*np.sin(f/2*t))@rot('y',0.02*r*np.sin(f*t))@rot('x',np.pi+0.03*r*np.sin(f/2*t+1)); return R,np.array([x,0.02*r*np.sin(f/2*t),z0+0.012*r*np.sin(f*t)])
    n=int(T/dt); P=[pose(k*dt) for k in range(n+1)]; R=np.array([p[0] for p in P]); X=np.array([p[1] for p in P]); from scipy.spatial.transform import Rotation as Ro
    wb=Ro.from_matrix(np.einsum('nji,njk->nik',R[:-1],R[1:])).as_rotvec()/dt; a=np.zeros_like(X); a[1:-1]=(X[2:]-2*X[1:-1]+X[:-2])/dt**2; fb=np.einsum('nji,nj->ni',R,a+[0,0,9.81])
    out=[]; buf=[]
    for k in range(n):
        h.add(k*dt,R[k],X[k])
        if k%2==0 and k>0: lio.add_imu_batch(np.array([[k*dt,*imu.measure(np.r_[wb[k-1:k+1].mean(0),fb[k-1:k+1].mean(0)])]]))
        if k%40==4 and k*dt>0.2:                                  # scan end 10 ms before 'now' so that the IMU covers it
            te=(k-4)*dt; s=lidar.scan(scene,h,te); r=lio.process(s.t0,s.t_end,s.xyz,s.rel_time)
            if r.ok and r.levelled:
                kk=min(n,int(round(r.t/dt))); out.append((r.t,r.T_world_imu[0,3] if False else np.nan,float(np.max(r.localizability)),r.matched/max(1,r.points_match),*r.T_world_imu[:3,3],*X[kk],np.sqrt(np.trace(np.asarray(r.pose_cov)[3:6,3:6]))))
    o=np.array(out); est=o[:,4:7]-o[0,4:7]; gt=o[:,7:10]-o[0,7:10]; e=np.linalg.norm(est,axis=1)-np.linalg.norm(gt,axis=1); mv=o[:,0]>still+2
    bad=o[:,2]>0.10; run=0; lat=None
    for q in range(len(o)):
        run=run+1 if bad[q] else 0
        if run>=10: lat=q; break
    print(f'   share of scans over the limit (moving) {bad[mv].mean():.2f}; would latch at '+('never' if lat is None else f't={o[lat,0]:.1f} s after {gt[lat,0]:.1f} m, error then {e[lat]:+.2f} m'))
    print(f'{kind:12s} sigma {sig*100:.1f} cm seed {seed}: distance {gt[-1,0]:.1f} m, along-corridor error end {e[-1]:+.2f} m max {np.abs(e).max():.2f} m | position_sigma p50 {np.median(o[mv,2]):.3f} max {o[mv,2].max():.3f} (limit 0.10) | match ratio min {o[mv,3].min():.2f} (limit 0.35) | filter 3-D sigma end {1e3*o[-1,10]:.1f} mm',flush=True)
if __name__=='__main__':
    for kind in ('featureless','niches'):
        for sig in (0.02,0.008):
            for seed in (0,1): run(kind,sig,seed)
