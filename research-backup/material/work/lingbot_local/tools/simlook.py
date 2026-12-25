import numpy as np, sys
z=np.load(sys.argv[1]); print("dev per slot",np.round(z["deviation"].mean(0),3))
T=z["T_true_map"]; tr=z["trace"]
k=np.arange(0,len(z["t"]),8)
for i in k:
    p=z["path"][i]; j=np.argmin(np.abs(tr[:,0]-z["t"][i])); w=(T[:2,:2]@p.T).T+T[:2,3]
    print("t %.1f robot (%.2f %.2f %.2f) first %s last %s reach %.2f"%(z["t"][i],*tr[j,1:4],np.round(w[0],2),np.round(w[-1],2),np.linalg.norm(w[-1]-tr[j,1:3])))
import cv2
cv2.imwrite("/home/user/work/lingbot_local/simimg.jpg",np.hstack([cv2.resize(i,(480,360)) for i in z["images"]]))
