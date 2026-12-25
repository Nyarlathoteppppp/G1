"""Real model inside the worker process, fed at 10 Hz from another interpreter (rt environment)."""
import time, numpy as np, threading, os
from realtime.vision.worker import *; from realtime.vision.lingbot_local import *; from realtime.config import g1
W="/home/user/work/lingbot_local/onnx/"
cam=g1.forward_camera(); T_bc=g1.T_BODY_IMU@cam.T_imu_cam
be=dict(kind="onnx",vision=W+"vision_640x480_fp32.onnx",head=W+"head_6x300_fp32.onnx",threads=1)
cfg=WorkerConfig("lb","realtime.vision.lingbot_local:PlannerModel",dict(camera=dict(name="f",width=640,height=480,K=cam.K.ravel().tolist()),T_body_cam=T_bc.ravel().tolist(),backend=be),
  python="/home/user/venvs/lingbot_local/bin/python",timeout=120,max_age=120,start_timeout=400)
if __name__=="__main__":
    im=np.random.default_rng(0).integers(0,255,(480,640,3),np.uint8); route=np.array([[0,0],[8,0.5]])
    with ModelWorker(cfg) as w:
        a=time.time(); print("ready",w.wait_ready(400),round(time.time()-a,1)); s=[];p=[];n=0;end=time.time()+300
        while time.time()<end and n<4:
            t=time.monotonic(); T=np.eye(4); T[0,3]=0.05*(t%100)*0
            b=time.perf_counter(); w.submit(im,t,**planner_request(T,route,None,3)); c=time.perf_counter(); r=w.poll(); d=time.perf_counter()
            s.append((c-b)*1e3);p.append((d-c)*1e3)
            if r is not None: n+=1; q=stamped_path(r); print("result",r.seq,round(r.infer_ms),"ms queue",round(r.queue_ms),"age",round(r.age,1),np.round(q.points_body[-1],2),q.goal_id,round(q.confidence,3),flush=True)
            time.sleep(0.1)
        print("submit ms p50/p99/max",np.percentile(s,[50,99,100]).round(2),"poll",np.percentile(p,[50,99,100]).round(2),len(s)); print(w.status())
