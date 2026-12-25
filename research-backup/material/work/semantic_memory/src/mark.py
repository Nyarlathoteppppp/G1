"""Points of the map cloud inside a hand-drawn rectangle of a view: depth histogram, box, and an overlay to check."""
import sys, numpy as np, cv2
W='/home/user/work/semantic_memory/out/'
v=np.load(W+'views.npz'); C=np.load(W+'map.npz')['cloud']
f=320.;cx,cy=319.5,239.5
def proj(n):
    T=np.linalg.inv(v['T_map_flu'][n]); p=C@T[:3,:3].T+T[:3,3]
    m=p[:,0]>.4; q=p[m]; return np.flatnonzero(m), 320-f*q[:,1]/q[:,0]-.5, 240-f*q[:,2]/q[:,0]-.5, q[:,0]
def mark(n,x0,y0,x1,y1,d0,d1,name=None):
    i,u,w,z=proj(n); m=(u>x0)&(u<x1)&(w>y0)&(w<y1)
    h,e=np.histogram(z[m],np.arange(0,15,.5)); print(name,n,'depth hist',dict((float(a),int(b)) for a,b in zip(e,h) if b>30))
    m&=(z>d0)&(z<d1); P=C[i[m]]; P=P[P[:,2]>-0.75]
    lo,hi=np.percentile(P,[2,98],axis=0); print('   n',len(P),'box',np.round(np.stack([lo,hi],1).ravel(),2).tolist())
    im=cv2.imread(W+f'views/{n:04d}.png'); 
    for a,b in zip(u[m][::3],w[m][::3]): cv2.circle(im,(int(a),int(b)),1,(0,0,255),-1)
    cv2.rectangle(im,(x0,y0),(x1,y1),(0,255,255),1); cv2.putText(im,name or '',(5,20),0,.6,(0,255,255),2); return im
J=eval(open(sys.argv[1]).read()); ims=[mark(*a[1:],name=a[0]) for a in J]
while len(ims)%3: ims.append(np.zeros_like(ims[0]))
cv2.imwrite(W+'marks.jpg',np.vstack([np.hstack(ims[i:i+3]) for i in range(0,len(ims),3)]))
