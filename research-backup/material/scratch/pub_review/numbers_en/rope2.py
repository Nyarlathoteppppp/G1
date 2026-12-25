import numpy as np, sys, cv2
sys.path.insert(0,"/home/user/G1")
from realtime.sensors.grandtour import GrandTourMission
S="/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/"
R=np.load(S+"e3_refs.npz")["rope"]; l=np.load(S+"lio2_HAUS-1.npz"); t=l["t"]; T=l["T"]
m=GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23"); c=m.camera("hdr_front"); s=m.image_stamps("hdr_front")
print("t",t[0],t[-1], "stamps", s[0], s[-1])
best=[]
for k in range(0,len(s),5):
    i=np.argmin(abs(t-s[k]))
    if abs(t[i]-s[k])>0.06: continue
    Tcw=np.linalg.inv(T[i]@c.T_imu_cam)
    p=R@Tcw[:3,:3].T+Tcw[:3,3]
    z=p[:,2]; ok=z>0.4
    u=c.K[0,0]*p[:,0]/np.where(ok,z,1)+c.K[0,2]; v=c.K[1,1]*p[:,1]/np.where(ok,z,1)+c.K[1,2]
    ok&=(u>300)&(u<1620)&(v>200)&(v<1100)
    if ok.any():
        d=np.linalg.norm(p,axis=1); d[~ok]=99; j=int(np.argmin(d)); best.append((d[j],k,j,u[j],v[j]))
best.sort(); print([(round(a,2),k,j,int(u),int(v)) for a,k,j,u,v in best[:12]])
used=[]
for a,k,j,u,v in best:
    if all(abs(k-q)>40 for q in used):
        used.append(k)
        im=m.image("hdr_front",k,c).image if hasattr(m.image("hdr_front",k,c),"image") else m.image("hdr_front",k,c).bgr
        x0,y0=int(max(0,min(1920-400,u-200))),int(max(0,min(1280-300,v-150)))
        q=im[y0:y0+300,x0:x0+400].copy(); q=cv2.resize(q,None,fx=3,fy=3,interpolation=cv2.INTER_NEAREST)
        cv2.circle(q,(int((u-x0)*3),int((v-y0)*3)),30,(0,255,0),1)
        cv2.imwrite(f"rope_{k}.png",q); print("saved",k,"distance",round(a,2),"at",int(u),int(v))
    if len(used)==3: break
