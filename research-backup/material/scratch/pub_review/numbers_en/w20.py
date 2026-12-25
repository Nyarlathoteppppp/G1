import numpy as np
z=np.load("/tmp/claude-0/s/952302915169/scratchpad/show/grow3.npz")
way=z["way"].astype(float); t=z["pt"]-z["pt"][0]
last=way[0];L=0;out={}
for a,tt in zip(way[1:],t[1:]):
    d=np.linalg.norm(a-last)
    if d>=0.2: L+=d; last=a
    for k in (5,10,15,20,30,70):
        if k not in out and tt>=k: out[k]=round(L,1)
print("walked after s:",out)
