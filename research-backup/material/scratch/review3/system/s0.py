import sys, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from mid import *
t=time.time()
w = room(-2, -5, 12, 5)
show("hall alone", run(w, (10, 0))); print(round(time.time()-t,1)); t=time.time()
w = room(-2, -5, 12, 5); w.walkers = [route([(11, 0.1), (-1.5, 0.1)], 1.0, 3.0)]
show("head on 1.0 m/s", run(w, (10, 0))); print(round(time.time()-t,1)); t=time.time()
w = room(-3, -4, 10, 4, (3.5, -4, 3.5, -0.475), (3.5, 0.475, 3.5, 4))
show("door alone", run(w, (7, 0))); print(round(time.time()-t,1))
