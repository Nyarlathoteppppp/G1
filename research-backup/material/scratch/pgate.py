import sys,numpy as np; sys.path.insert(0,'/home/user/work/lio_dev')
from realtime.benchmarks.trajectory import prism_error
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/'+sys.argv[1]); tq,p=m.prism()
t=np.array([s.t_end for s in m.scans(0,None)])
for f in sys.argv[2:]:
    T=np.load(f)['T']; e=prism_error(t[60:],T[60:],tq,p); print(f.split('/')[-1],round(e['ate_rmse'],4),round(e['ate_max'],3))
