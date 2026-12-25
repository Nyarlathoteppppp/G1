import time,sys,numpy as np,os
sys.path.insert(0,"/home/user/G1")
from realtime.vision.worker import *; from realtime.vision.lingbot_local import *
from realtime.config import g1; from realtime.geometry import make
c=g1.forward_camera(); o="/home/user/work/lingbot_local/onnx/"
cfg=WorkerConfig("rev","realtime.vision.lingbot_local:PlannerModel",args=dict(camera=dict(name="forward",width=640,height=480,K=c.K.ravel().tolist()),T_body_cam=(g1.T_BODY_IMU@c.T_imu_cam).ravel().tolist(),
  backend=dict(kind="openvino",vision=o+"vision_640x480_fp32.onnx",head=o+"head_6x300_fp32.onnx",threads=2)),python="/home/user/venvs/lingbot_local/bin/python",timeout=20,max_age=10)
rng=np.random.default_rng(0); im=rng.integers(0,255,(480,640,3),np.uint8); route=np.column_stack([np.linspace(0,8,80),np.zeros(80)]); sub=[];inf=[];age=[]
with ModelWorker(cfg) as w:
    t0=time.time(); print("ready",w.wait_ready(120),round(time.time()-t0,1)); t0=time.monotonic(); n=0
    while time.monotonic()-t0<45:
        t=time.monotonic(); T=make(None,[0.5*(t-t0),0,0]); a=time.perf_counter(); w.submit(im,t,**planner_request(T,route,T@g1.T_BODY_IMU@c.T_imu_cam,1)); sub.append(1e3*(time.perf_counter()-a))
        r=w.poll()
        if r: p=stamped_path(r); inf.append(r.infer_ms); age.append(r.age); assert np.isfinite(p.points_odom).all()
        time.sleep(0.1)
    print(w.status()); print("submit",np.percentile(sub,[50,99,100]).round(2),len(sub),"infer",np.percentile(inf,[50,95,100]).round(0),len(inf),"age",np.percentile(age,[50,100]).round(2)); print(p.points_odom[-1],p.T_odom_body[:2,3],os.getloadavg()[0])
print([f for f in os.listdir("/dev/shm") if "g1rt_model_rev" in f])
