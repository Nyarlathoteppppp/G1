import sys,numpy as np,cv2
from realtime.visualization.render import render_map,look_at
d=np.load(sys.argv[1]); m=(d['views']>=2)&(d['hits']>=2); x,c=d['xyz'][m],d['rgb'][m]; print(m.sum(), 'z',np.percentile(x[:,2],[1,50,99]),'xy',np.percentile(x[:,:2],[1,99],axis=0))
g=(d['hits']>=2)&~m; x2=d['xyz'][g]; c2=np.full((g.sum(),3),0.12,np.float32)
X=np.r_[x,x2]; C=np.r_[c,c2]; W,H=960,640; K=np.array([[620,0,W/2],[0,620,H/2],[0,0,1.]])
ctr=np.median(x,0); ims=[]
gain=0.5/np.percentile(c,90)
for eye,tar in (((-3,-7,6),(4,0,0)),((3,-1,9),(3.2,0,0)),((0,0,1.2),(6,2,0.2))):
    im,_=render_map(X,C*gain,look_at(np.array(eye)+0*ctr,np.array(tar)),K,(H,W)); ims.append(im)
cv2.imwrite(sys.argv[2],np.hstack(ims))
