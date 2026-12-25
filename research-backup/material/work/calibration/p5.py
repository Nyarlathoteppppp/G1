import sys; sys.path.insert(0,'/home/user/work/calibration')
from p2 import *; from realtime.calibration.online import *
import os
ref=CameraCalibration.of(c)
def stream(d,knock=None):
    tr=CameraTracker(PairCalibrator(c,lio),ref.plus(d)); ms=[]; tr.pairs.cfg.max_partners=4
    for k in np.nonzero((st>base+t0)&(st<base+t1))[0]:
        if not tr.wants(st[k]): continue
        j=np.nonzero(np.abs(ts-st[k])<1.0)[0]; cl=thin(np.concatenate([S[q][1] for q in j]),.03)
        t=time.perf_counter(); s=tr.offer(np.asarray(im[k]),st[k],cl); ms.append(1e3*(time.perf_counter()-t))
        if len(ms)%4==0: print('%5.1f'%(st[k]-base-t0),'L',tr.level,s.health.value,(tr.filter.x.minus(ref)*DISPLAY_UNITS),'sig',s.sigma*DISPLAY_UNITS,tr.filter._settled,s.weak_components(tr.filter.cfg),flush=True)
    print('ms',np.percentile(ms,[50,95]),'rej',tr.filter.rejected,'load',os.getloadavg()[0],tr.changes)
stream(np.r_[.0175,-.0175,.0175,.03,.03,-.03,.02,0])
