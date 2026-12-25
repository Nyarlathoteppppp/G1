import sys, time, json, types
import numpy as np, torch
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
from transformers.models.qwen3_5.configuration_qwen3_5 import Qwen3_5VisionConfig
from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5VisionModel
torch.set_num_threads(int(sys.argv[1])); torch.manual_seed(0)
cfg = Qwen3_5VisionConfig(**json.load(open(sys.argv[2]))['vision_config']); cfg._attn_implementation = 'sdpa'
dt = dict(fp32=torch.float32, bf16=torch.bfloat16)[sys.argv[3]]
reps = int(sys.argv[4]) if len(sys.argv) > 4 else 7
model = Qwen3_5VisionModel(cfg).eval().requires_grad_(False)
print('params', sum(p.numel() for p in model.parameters()), 'threads', torch.get_num_threads(), 'dtype', dt, flush=True)
model = model.to(dt)
for (h, w) in ((288, 512), (352, 640), (480, 640)):
    gh, gw = h // 16, w // 16
    x = torch.randn(gh * gw, 3 * 2 * 16 * 16).to(dt); g = torch.tensor([[1, gh, gw]])
    ts = []
    with torch.inference_mode():
        for i in range(reps + 2):
            t = time.perf_counter(); o = model(x, grid_thw=g).pooler_output; ts.append((time.perf_counter() - t) * 1e3)
    ts = np.array(ts[2:])
    print(f"{w}x{h} patches={gh*gw} merged={o.shape[0]} p50={np.median(ts):.0f} ms min={ts.min():.0f} max={ts.max():.0f}", flush=True)
