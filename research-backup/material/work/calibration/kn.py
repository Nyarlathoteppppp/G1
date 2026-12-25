import sys; sys.path.insert(0,'/home/user/work/calibration')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
import realtime.calibration.online as on
np.set_printoptions(precision=2,suppress=True,linewidth=200)
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'); data=load(m,102); im=load_images(m,sys.argv[1],.5,1500,Path('/home/user/work/calibration/cache'))
oc=OnlineCalibrator.contradiction
def con(self,*a):
    s=oc(self,*a)
    if s is not None: print('   ask',s*DISPLAY_UNITS, self.groups,flush=True)
    return s
OnlineCalibrator.contradiction=con
om=np.median
class NP:
    def __getattr__(s,k): return getattr(np,k)
    def median(s,x): r=om(x); (isinstance(x,list) and x and x[0]<5) and print('   ratio',r); return r
on.np=NP()
z=np.zeros(8)
for kt in (None,70):
    r=stream(data,im,40,100,z,kt,injection(deg=1.0)); print(sys.argv[1],kt,r['changes'],r['final']['error'],r['ms_p50_p95_p99_max'],r['load'],[ (h['t'],h['error'][:3]) for h in r['history'][-50::8]] if kt else '',flush=True)
