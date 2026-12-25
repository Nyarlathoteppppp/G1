import sys,numpy as np,json
sys.path.insert(0,'/home/user/G1')
from realtime.sensors.grandtour import GrandTourMission
from realtime.benchmarks.trajectory import prism_error
from scipy.spatial.transform import Rotation
m=GrandTourMission(sys.argv[1]); t,p,q=m.dlio(); T=np.tile(np.eye(4),(len(t),1,1)); T[:,:3,:3]=Rotation.from_quat(q).as_matrix(); T[:,:3,3]=p
tq,pr=m.prism(); e=prism_error(t,T,tq,pr); print('DLIO(Hesai) ',{k:(round(v,4) if isinstance(v,float) else v) for k,v in e.items() if not k.startswith('_')})
d=np.load(sys.argv[2]); e=prism_error(d['t'],d['T'],tq,pr); print('ours(MID360)',{k:(round(v,5) if isinstance(v,float) else v) for k,v in e.items() if not k.startswith('_')})
r=d['rows']; import collections
print('worst ms scans', np.argsort(r[:,1])[-5:], np.sort(r[:,1])[-5:]); print('stage at worst', r[np.argsort(r[:,1])[-3:],2:6])
print('gyro bias end', r[-1,17:20], 'std over last half', r[len(r)//2:,17:20].std(0), 'accel bias std', r[len(r)//2:,20:23].std(0))
print('localizability med/p99/max', np.median(r[:,11:14],0), np.percentile(r[:,11:14],99,axis=0), r[:,11:14].max(0))
