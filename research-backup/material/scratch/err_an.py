import sys,numpy as np
from realtime.sensors.grandtour import GrandTourMission
from realtime.benchmarks.trajectory import prism_error
from scipy.spatial.transform import Rotation
for mname in sys.argv[1:]:
    m=GrandTourMission('/home/user/data/grandtour/'+mname); t,p,q=m.dlio(); T=np.tile(np.eye(4),(len(t),1,1)); T[:,:3,:3]=Rotation.from_quat(q).as_matrix(); T[:,:3,3]=p
    tq,pr=m.prism(); e=prism_error(t,T,tq,pr); print(mname,'DLIO ate',round(e['ate_rmse'],4),'max',round(e['ate_max'],3),'rte10',round(e.get('rte_10m',-1),4))
    d=np.load(f'/tmp/claude-0/s/952302915169/scratchpad/lio_{mname}.npz'); e=prism_error(d['t'],d['T'],tq,pr); er=e['_est']-e['_gt']
    print('  ours ate',round(e['ate_rmse'],4),'rms xyz',np.sqrt((er**2).mean(0)).round(4),'gt range',np.ptp(e['_gt'],axis=0).round(2))
    n=len(er); k=np.linspace(0,n-1,12).astype(int); print('  err over time (cm):',[tuple((100*er[i]).round(1)) for i in k])
    r=d['rows']; j=np.searchsorted(r[:,0],e['_t'][k]); j=np.clip(j,0,len(r)-1); print('  matched',r[j,6].astype(int),'normalized',r[j,10].round(2)); print('  loc p99',np.percentile(r[:,11:14],99,axis=0).round(4), 'clipped',int(r[:,14].sum()))
