import sys,time,numpy as np,openvino as ov
hint=sys.argv[1]; n=int(sys.argv[2])
core=ov.Core(); print(core.get_property("CPU","OPTIMIZATION_CAPABILITIES"))
a=time.perf_counter()
m=core.compile_model("/home/user/work/lingbot_local/onnx/vision_640x480_fp32.onnx","CPU",{"INFERENCE_NUM_THREADS":n,"PERFORMANCE_HINT":"LATENCY","INFERENCE_PRECISION_HINT":hint})
print("compile",time.perf_counter()-a)
from realtime.vision.lingbot_local import patches
x=patches(np.random.default_rng(0).integers(0,255,(480,640,3),np.uint8))
for i in range(6):
    a=time.perf_counter();c=time.process_time();f=m([x])[0];b=time.perf_counter();print(hint,n,"wall %.0f cpu %.0f"%((b-a)*1e3,(time.process_time()-c)*1e3),flush=True)
