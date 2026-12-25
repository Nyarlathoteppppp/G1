import numpy as np, zipfile, io
p="/tmp/claude-0/s/952302915169/scratchpad/show/grow3.npz"
z=np.load(p)
print({k:z[k].shape for k in ("t","n","way","image","pt","count","first","key","voxel") if k in z.files}, float(z["voxel"]))
way=z["way"].astype(float); t=z["t"]; n=z["n"]; t0=z["pt"][0]
def acc(way,s=0.2):
    w=[0.0]; last=way[0]; L=0.0
    for a in way[1:]:
        d=float(np.linalg.norm(a-last))
        if d>=s: L+=d; last=a
        w.append(L)
    return np.array(w)
w=acc(way)
for i in (1,75,151,153,155,len(t)-1): print(i,"t",round(float(t[i]-t0),1),"walked",round(w[int(n[i])],1))
print("whole",round(w[-1],1),"s",round(float(z['pt'][-1]-t0),1), "horizontal", round(acc(way[:, :2]*1.0)[-1],1))
order=list(range(1,len(t),2))+([len(t)-1] if (len(t)-2)%2 else [])
order=[i for i in order if i<=153]
people={23,25,27,29,31,51,53,55,57,63,65,95,105,111,113,115,121,159,161,163}
old=[i for i in order if i in people]
print("frames",len(order),"with an older inset",len(old),old)
idx=z["image"][n]
held=None
for i in order:
    if i not in people or held is None: held=i
    if i in people: print(i,"t",round(float(t[i]-t0),1),"inset from",round(float(t[held]-t0),1))
