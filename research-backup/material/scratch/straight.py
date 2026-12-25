import numpy as np
O='/tmp/claude-0/s/952302915169/scratchpad/'
d=np.load(O+'lc_a.npz'); T,R=d['T'],d['R']; t=R[:,0]; p=T[:,:3,3]
i0=int(np.flatnonzero(R[:,2])[-1]); 
# straight walking segments: heading of travel over 1 m windows
s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1))]
k=i0; segs=[]
while k<len(p)-10:
    j=k+10; best=None
    while j<len(p):
        q=p[k:j,:2]; a=q[-1]-q[0]; L=np.linalg.norm(a)
        if L>1:
            u=a/L; dev=np.abs((q-q[0])@np.array([-u[1],u[0]])).max()
            if dev>0.35: break
            best=(j,L)
        elif t[j]-t[k]>40: break
        j+=5
    if best and best[1]>8: segs.append((k,best[0],best[1])); k=best[0]
    else: k+=10
for a,b,L in segs: print(a,b,'t',round(t[a]-t[0],1),round(t[b-1]-t[0],1),'len',round(L,1),'from',p[a].round(1),'to',p[b-1].round(1),'speed',round(L/(t[b-1]-t[a]),2))
