import numpy as np
z=np.load("/tmp/claude-0/s/952302915169/scratchpad/show/grow3.npz")
way=z["way"].astype(float); t=z["pt"]-z["pt"][0]
last=way[0];L=0;w=[0.]
for a in way[1:]:
    d=np.linalg.norm(a-last)
    if d>=0.2: L+=d; last=a
    w.append(L)
w=np.array(w)
for a,b in ((0,20),(30,50),(40,60)):
    i,j=np.searchsorted(t,[a,b]); print(a,b,"walked",round(w[j]-w[i],1),"m")
