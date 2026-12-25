import sys; sys.path.insert(0,'/home/user/G1')
from realtime.tests.test_calibration import *
v,g=rates(np.array([0.15, 0.15, 0.6]), 0.083)
r=coarse_calibration(v,g); print(r)
from realtime.calibration.coarse import time_offset
print(time_offset(v,g))
