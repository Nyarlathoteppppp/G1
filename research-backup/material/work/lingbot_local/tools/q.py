from pathlib import Path; import time
from realtime.vision.export_onnx import quantize
t=time.time(); d=Path("/home/user/work/lingbot_local/onnx")
print(quantize({"vision":d/"vision_640x480_fp32.onnx"}), time.time()-t)
