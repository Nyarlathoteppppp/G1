"""Clusters of map points on the motorcycle platform that look red in the views."""
import numpy as np,cv2
W='/home/user/work/semantic_memory/out/'
v=np.load(W+'views.npz'); C=np.load(W+'map.npz')['cloud']
C=C[(C[:,0]>-20)&(C[:,0]<0)&(C[:,1]>-42)&(C[:,1]<-26)&(C[:,2]>-.7)&(C[:,2]<1.5)]
red=np.zeros(len(C)); seen=np.zeros(len(C))
for n,T in enumerate(v['T_map_flu']):
    M=np.linalg.inv(T); q=C@M[:3,:3].T+M[:3,3]; f=(q[:,0]>1)&(q[:,0]<9); u=319.5-320*q[:,1]/np.maximum(q[:,0],.1); w=239.5-320*q[:,2]/np.maximum(q[:,0],.1)
    i=np.flatnonzero(f&(u>2)&(u<637)&(w>2)&(w<477))
    if len(i)<200: continue
    a,b=u[i].astype(int),w[i].astype(int); zb=np.full((60,80),99.); np.minimum.at(zb,(b//8,a//8),q[i,0]); zb=cv2.erode(zb,np.ones((3,3)))
    k=q[i,0]<zb[b//8,a//8]+.25; i,a,b=i[k],a[k],b[k]
    h=cv2.cvtColor(cv2.imread(W+f'views/{n:04d}.png'),cv2.COLOR_BGR2HSV)[b,a]
    r=((h[:,0]<8)|(h[:,0]>172))&(h[:,1]>130)&(h[:,2]>70)
    red[i]+=r; seen[i]+=1
P=C[(seen>=2)&(red/np.maximum(seen,1)>.5)]
print(len(P)); g=np.floor(P[:,:2]/.25).astype(int); g0=g.min(0); G=np.zeros(g.max(0)-g0+1,np.uint8); np.add.at(G,tuple((g-g0).T),1)
n,L,_,_=cv2.connectedComponentsWithStats((G>=4).astype(np.uint8),connectivity=8)
for c in range(1,n):
    m=L[tuple((g-g0).T)]==c
    if m.sum()>30: print(c,m.sum(),np.round(np.percentile(P[m],[2,98],axis=0).T.ravel(),2).tolist())
a=np.array([-9.22,-33.774,-.164]); print('nearest red point to answer',np.linalg.norm(P-a,axis=1).min())
