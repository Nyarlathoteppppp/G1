import sys,numpy as np,cv2
W='/home/user/work/semantic_memory/out/'; g=np.load(W+'map.npz'); C=g['cloud']; v=np.load(W+'views.npz')
def bev(x0,x1,y0,y1,z0=-.6,z1=1.3,s=60):
    m=(C[:,0]>x0)&(C[:,0]<x1)&(C[:,1]>y0)&(C[:,1]<y1)&(C[:,2]>z0)&(C[:,2]<z1); P=C[m]
    im=np.zeros((int((y1-y0)*s),int((x1-x0)*s)),np.float32); h=np.full_like(im,-1)
    u=((P[:,0]-x0)*s).astype(int); w=((y1-P[:,1])*s).astype(int); w=np.clip(w,0,im.shape[0]-1)
    q=((P[:,2]-z0)/(z1-z0)*200+55); 
    for du in (0,1,2):
        for dw in (0,1,2): np.maximum.at(im,(np.clip(w+dw,0,im.shape[0]-1),np.clip(u+du,0,im.shape[1]-1)),q)
    o=cv2.applyColorMap(im.astype(np.uint8),cv2.COLORMAP_TURBO); o[im==0]=0
    for x in range(int(np.ceil(x0)),int(x1)+1): cv2.line(o,(int((x-x0)*s),0),(int((x-x0)*s),o.shape[0]),(70,70,70),1); cv2.putText(o,str(x),(int((x-x0)*s)+2,12),0,.4,(255,255,255),1)
    for y in range(int(np.ceil(y0)),int(y1)+1): cv2.line(o,(0,int((y1-y)*s)),(o.shape[1],int((y1-y)*s)),(70,70,70),1); cv2.putText(o,str(y),(2,int((y1-y)*s)-2),0,.4,(255,255,255),1)
    for n,T in enumerate(v['T_map_flu']):
        p=T[:3,3]
        if x0<p[0]<x1 and y0<p[1]<y1: cv2.circle(o,(int((p[0]-x0)*s),int((y1-p[1])*s)),2,(255,0,255),-1)
    return o
a=[float(x) for x in sys.argv[1:5]]; s=float(sys.argv[5]); z=[float(x) for x in sys.argv[6:8]] or [-.6,1.3]
cv2.imwrite(W+'bev.jpg',bev(*a,*z,s=s)); print('ok')
