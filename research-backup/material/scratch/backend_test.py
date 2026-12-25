import sys,time,numpy as np
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission
from realtime.benchmarks.lio_grandtour import make_config
from realtime.mapping.backend import MapBackend, BackendConfig
from realtime.geometry import inv, rotation_angle
name=sys.argv[1]; stop=int(sys.argv[2]) if len(sys.argv)>2 else None
m=GrandTourMission('/home/user/data/grandtour/'+name); lio=_core.Lio(make_config(m,[])); imu=m.imu(); k=0; b=MapBackend(); tl=[]; loops=[]; traj=[]
for s in m.scans(0,stop):
    j=np.searchsorted(imu[:,0],s.t_end+0.006); lio.add_imu_batch(imu[k:j]); k=j; r=lio.process(s.t0,s.t_end,s.xyz,s.rel_time)
    if not r.levelled: continue
    T=r.T_world_imu; traj.append((r.t,T)); kf=b.add_scan(r.t,T,lio.last_points_imu())
    if kf is None: continue
    t=time.perf_counter(); l=b.detect_loop(kf)
    if l is None: continue
    dt=time.perf_counter()-t; loops.append(l); tl.append(dt*1e3)
    if l.accepted:
        t=time.perf_counter(); c=b.optimize(); to=(time.perf_counter()-t)*1e3
print(name,'keyframes',len(b.keyframes),'MB',round(b.bytes()/1e6,2),'loops tried',len(loops),'accepted',sum(l.accepted for l in loops))
if loops: print(' detect ms p50/max',np.median(tl).round(1),max(tl).__round__(1),'last optimize ms',round(to,1) if any(l.accepted for l in loops) else None); print(' shifts cm',[round(l.shift*100,1) for l in loops if l.accepted][:20],' inlier',[round(l.inlier_ratio,2) for l in loops][:20],'loc',[round(l.localizability,3) for l in loops][:12])
# leave-one-out relocalisation: the reference excludes everything within 12 m of travel around the query
K=b.keyframes; res=[]; step=int(sys.argv[3]) if len(sys.argv)>3 else 3
for q in K[2::step]:
    ref=[k.id for k in K if abs(k.travel-q.travel)>12]
    if len(ref)<5: continue
    dmin=min(np.linalg.norm(K[i].T_map_imu[:3,3]-q.T_map_imu[:3,3]) for i in ref)
    t=time.perf_counter(); r=b.relocalize(b._source(q),q.T_odom_imu,ref); dt=time.perf_counter()-t; d=inv(q.T_map_imu)@r.T_map_imu
    res.append((bool(r.ok),dmin,np.linalg.norm(d[:3,3])*100,np.degrees(rotation_angle(d[:3,:3])),r.inlier_ratio,r.runner_up,dt))
    if len(res)>=14: break
print(' reloc n',len(res))
for x in res: print('  ok=%d nearest %.1f m | err %.1f cm %.2f deg | inlier %.2f second %.2f | %.2f s'%x)
ok=[x for x in res if x[0]]; good=[x for x in ok if x[2]<20 and x[3]<2]
print(' accepted',len(ok),'correct',len(good),'false accepts',len(ok)-len(good),'| near places (<2 m)',sum(x[1]<2 for x in res),'recalled',sum(x[1]<2 and x[0] for x in res))
b.save('/tmp/claude-0/s/952302915169/scratchpad/mapsave_'+name)
