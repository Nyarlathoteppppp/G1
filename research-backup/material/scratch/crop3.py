import pickle, cv2, numpy as np
rows=pickle.load(open('/tmp/claude-0/s/952302915169/scratchpad/crops.pkl','rb')); t=[]
for q,p,s,i,b in (rows[0],rows[2]):
    im=cv2.imread('/home/user/work/semantic_memory/out/views/%04d.png'%i); cx,cy=(b[0]+b[2])/2,(b[1]+b[3])/2; h=int(max(b[2]-b[0],b[3]-b[1])*0.9)
    x0,y0=max(0,int(cx-h)),max(0,int(cy-h)); t.append(cv2.resize(im[y0:y0+2*h,x0:x0+2*h],(500,500),interpolation=cv2.INTER_CUBIC))
cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/crop3.jpg',np.hstack(t))
