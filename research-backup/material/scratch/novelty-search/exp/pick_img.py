import sys, json, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
B='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/'
tl=zarr1(B+'lp/livox_points/timestamp'); ti=zarr1(B+'2024-11-11-16-14-23/hdr_front/timestamp')
for t in (104.5,146.8,187.0,211.5,298.4): i=int(np.argmin(np.abs(ti-(tl[0]+t)))); print(t,i,round(float(ti[i]-tl[0]-t),3))
