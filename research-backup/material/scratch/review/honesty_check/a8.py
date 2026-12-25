import numpy as np, json
S="/tmp/claude-0/s/952302915169/scratchpad/reloc/"
for k in range(4):
    z=np.load(S+f"map{k}_truth.npz",allow_pickle=True)
    print(k,{n:(z[n].shape if hasattr(z[n],"shape") else z[n]) for n in z.files})
    if "trace" in z.files:
        t=z["trace"]; print("   trace t from",t[0,0],"to",t[-1,0],"start",t[0,1:4].round(2),"path",np.linalg.norm(np.diff(t[:,1:3],axis=0),axis=1).sum().round(1))
q=np.load(S+"queries_changed.npz"); print({n:q[n].shape for n in q.files})
