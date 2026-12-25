"""Element-wise comparison with the released LocalPlanner on real images, identical poses and stamps."""
import sys, time, json, numpy as np, cv2, torch
torch.set_num_threads(1)
from PIL import Image
W="/home/user/work/lingbot_local/weights"; S="/home/user/robbyant/lingbot-navi"
sys.path.insert(0,S)
from lingbot_navi.local_planner import LocalPlanner, LocalPlannerOptions
from realtime.vision.lingbot_local import *
from realtime.vision import lingbot_local as L
from realtime.geometry import *
import glob
files=sorted(glob.glob("/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front/*.jpeg"))[600:600+14*4:4]
off=LocalPlanner.from_pretrained(W+"/local_planner/checkpoint.pt",W+"/navigation_transformer",device="cpu",options=LocalPlannerOptions())
route=np.array([[0,0,0.],[2,0.1,0],[4,1.0,0],[6,3,0.]])
ses=off.start(route)
# pixels
im=cv2.resize(cv2.imread(files[0]),(640,480))
pp=off._processor(images=[Image.fromarray(im[:,:,::-1])])["pixel_values"].numpy()
mine=patches(im); print("pixel max diff",np.abs(pp-mine).max(), pp.shape)
cfg=LingBotLocalConfig(view="raw",reference_period=0.3)
be=TorchBackend(W,S,"bf16",1)
cam=CameraModel("raw",640,480,np.array([[320,0,319.5],[0,320,239.5],[0,0,1.]]))
Tbc=make(R_FLU_OPTICAL)
pl=LingBotLocalPlanner(be,cam,Tbc,cfg)
res=[]
for k,f in enumerate(files):
    im=cv2.resize(cv2.imread(f),(640,480))
    T=make(rot("z",0.05*k)@rot("y",0.03*np.sin(k)),[0.17*k,0.01*k*k,0.02*np.sin(k)])
    q=matrix_to_quat(T[:3,:3])
    a=time.perf_counter(); o=ses.step(Image.fromarray(im[:,:,::-1]),position=T[:3,3],rotation_xyzw=q); b=time.perf_counter()
    m=pl.predict(im,0.1*k,T,route,0)
    p=o.prediction
    res.append((np.abs(p.local_trajectory_ego-m.points_view).max(),np.abs(p.action_probabilities-m.actions).max(),np.abs(p.arrival_probabilities-m.arrival).max(),
      (p.action_probabilities.argmax(1)==m.actions.argmax(1)).all(),len(m.image_ages),len(p.diagnostics["observed_frame_indices"]), np.abs(np.array(p.diagnostics["observed_frame_times_s"])-m.image_ages).max()))
    print(k,"%.2e %.2e %.2e"%res[-1][:3],res[-1][3:],"official %.0f ms mine"%((b-a)*1e3),{k:round(v,1) for k,v in m.ms.items()}, flush=True)
r=np.array([x[:3] for x in res]); print("max",r.max(0))
