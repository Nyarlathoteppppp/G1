"""Shows what is at given map points: best views with the point marked."""
import sys,numpy as np,cv2
W='/home/user/work/semantic_memory/out/'; v=np.load(W+'views.npz'); P=eval(sys.argv[1]); ims=[]
for name,p in P.items():
    c=[]
    for n,T in enumerate(v['T_map_flu']):
        M=np.linalg.inv(T); q=M[:3,:3]@np.array(p)+M[:3,3]
        if q[0]>1.0:
            u,w=319.5-320*q[1]/q[0],239.5-320*q[2]/q[0]
            if 60<u<580 and 40<w<440:
                r,k=int(w//32),int(u//32); d=v['depth'][n][max(0,r-1):r+2,max(0,k-1):k+2]
                vis=np.isfinite(d).any() and np.nanmax(d)>q[0]-1.0
                c.append((q[0]+abs(u-320)/200+(0 if vis else 50),n,int(u),int(w)))
    c.sort(); pick=[]
    for x in c:
        if all(abs(x[1]-y[1])>6 for y in pick): pick.append(x)
        if len(pick)==3: break
    for d,n,u,w in pick:
        im=cv2.imread(W+f'views/{n:04d}.png'); cv2.drawMarker(im,(u,w),(0,0,255),0,40,3); cv2.putText(im,f'{name} v{n} d{d:.1f}',(5,24),0,.8,(0,0,255),2); ims.append(im)
    while len(ims)%3: ims.append(np.zeros((480,640,3),np.uint8))
cv2.imwrite(W+'where.jpg',cv2.resize(np.vstack([np.hstack(ims[i:i+3]) for i in range(0,len(ims),3)]),None,fx=.8,fy=.8,interpolation=cv2.INTER_AREA))
