import sys; sys.path.insert(0,'/home/user/work/calibration')
from p2 import *; from realtime.calibration.online import *
ref=CameraCalibration.of(c); step,part=float(sys.argv[4]),int(sys.argv[5])
def go(d,verbose=True):
    pc=build(step); pc.cfg.max_partners=part; t=time.perf_counter()
    r=refine(pc,ref.plus(d),ref.plus(d)); 
    if verbose:
        for l,x in r.history: print(l,x.minus(ref)*DISPLAY_UNITS)
    print('FINAL',r.calibration.minus(ref)*DISPLAY_UNITS,'sig',r.sigma*DISPLAY_UNITS,'kf',len(pc.keyframes),'pairs',r.pairs,'it',r.iterations,'res %.3f'%r.residual,'%.1fs'%(time.perf_counter()-t),'unobs',r.unobservable,flush=True)
if __name__=='__main__':
    go(np.zeros(8)); go(np.r_[.0175,-.0175,.0175,.03,.03,-.03,.02,0]); go(np.r_[-.0175,.0175,-.0175,-.03,-.03,.03,-.05,0],False)
