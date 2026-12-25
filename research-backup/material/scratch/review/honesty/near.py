import numpy as np
A=[]
for name in ("depth_camera_front_upper","depth_camera_front_lower"):
    R=np.load(f"/tmp/claude-0/s/952302915169/scratchpad/near/{name}.npy"); A.append(R)
    print(name,'pairs',len(R),'frames',len(np.unique(R[:,0])),'frame index range',R[:,0].min(),R[:,0].max())
    for a,b in ((.3,.6),(.6,1),(1,1.5),(1.5,2),(2,2.5),(2.5,3),(3,4)):
        s=(R[:,1]>=a)&(R[:,1]<b)
        if s.sum()>100:
            x=R[s,2]; print(f"  {a:3.1f}-{b:3.1f} n {s.sum():7d} median {np.median(x)*100:6.2f} rs {1.4826*np.median(np.abs(x-np.median(x)))*100:5.2f} |dz|>6cm {np.mean(np.abs(x)>.06)*100:6.2f}% dz>+6cm {np.mean(x>.06)*100:6.2f}% dz<-6cm {np.mean(x<-.06)*100:6.2f}%")
R=np.vstack(A); print('both pairs',len(R),'frames',sum(len(np.unique(x[:,0])) for x in A), len(np.unique(R[:,0])))
for a,b in ((.3,.6),(.6,1),(1,1.5),(1.5,2),(2,2.5),(2.5,3),(3,4)):
    s=(R[:,1]>=a)&(R[:,1]<b)
    if s.sum()>100:
        x=R[s,2]; print(f"  {a:3.1f}-{b:3.1f} n {s.sum():7d} median {np.median(x)*100:6.2f} rs {1.4826*np.median(np.abs(x-np.median(x)))*100:5.2f} |dz|>6cm {np.mean(np.abs(x)>.06)*100:6.2f}% >15cm {np.mean(np.abs(x)>.15)*100:.2f}%")
