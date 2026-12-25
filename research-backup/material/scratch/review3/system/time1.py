import time, json, sys
import numpy as np
from realtime import _core
from realtime.benchmarks import encounters as E
import realtime
print(realtime.__file__)
t=time.time(); r=E.run("crossing", 3, max_time=60); print(json.dumps(r), round(time.time()-t,1),"s")
t=time.time(); r=E.run("conflict", 3, max_time=60); print(json.dumps(r), round(time.time()-t,1),"s")
