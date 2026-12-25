import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, cv2, time
from realtime.simulation.world import SCENES
from realtime.simulation.detector import ColorModel, word_vector
from realtime.simulation.sensors import SimCamera
from realtime.sensors.camera_file import named_camera
from realtime.config import g1
from realtime.geometry import make, rot
from realtime.vision.open_vocabulary import Detections
w=SCENES['office'](); sc,_=w.scene(); cam=named_camera('forward',(640,480)); C=SimCamera(cam,np.random.default_rng(0))
class Still:
    def __init__(s,T): s.T=T
    def at(s,t): n=len(t); return np.repeat(s.T[None,:3,:3],n,0), np.repeat(s.T[None,:3,3],n,0)
m=ColorModel('office',0.0); print(m.labels)
for x,y,yaw in ((11.0,2.2,0.4),(9.5,1.5,0.4),(3.0,0.0,0.0),(5.0,0.0,0.0)):
    T=make(rot('z',yaw),[x,y,0.79])@g1.T_BODY_IMU
    im,_=C.capture(sc,Still(T),0.0); t=time.perf_counter(); a,info=m(im,{'texts':['extinguisher']}); ms=1e3*(time.perf_counter()-t)
    d=Detections.unpack(a[1:]); names=[m.labels[int(np.argmax([v@word_vector(l) for l in m.labels]))] for v in d.vectors]
    print((x,y,yaw),round(ms,1),'ms',[(n,b.astype(int).tolist()) for n,b in zip(names,d.boxes)][:8], d.scores(a[:1,7:])[:,0].round(2).tolist()[:8])
T=make(rot('z',0.4),[11.0,2.2,0.79])@g1.T_BODY_IMU
im,dep=C.capture(sc,Still(T),0.0); cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/cm.png',im)
x=im.astype(float); red=(x[:,:,2]>1.6*x[:,:,1])&(x[:,:,2]>1.6*x[:,:,0]); print(red.sum()); 
if red.any(): print(np.median(x[red],0), np.percentile(x[red]/x[red].sum(1,keepdims=True),[5,50,95],axis=0).round(3))
