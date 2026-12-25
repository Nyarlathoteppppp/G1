import numpy as np, sys
sys.path.insert(0,"/home/user/G1")
from realtime.sensors.grandtour import GrandTourMission
S="/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/"
r=np.load(S+"e3_refs.npz"); l=np.load(S+"lio2_HAUS-1.npz")
print({k:r[k].shape for k in r.files}); print({k:l[k].shape for k in l.files})
m=GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
c=m.camera("hdr_front"); print(c.width,c.height,c.K,c.D,c.distortion_model if hasattr(c,"distortion_model") else "")
s=m.image_stamps("hdr_front"); print(len(s), s[0], s[-1])
