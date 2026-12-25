import sys, time, json
import numpy as np, torch
from transformers.models.qwen3_5.configuration_qwen3_5 import Qwen3_5VisionConfig
from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5VisionModel
torch.set_num_threads(1); torch.manual_seed(0)
cfg = Qwen3_5VisionConfig(**json.load(open(sys.argv[1]))['vision_config']); cfg._attn_implementation = 'sdpa'
with torch.device('meta'): m = Qwen3_5VisionModel(cfg)
m = m.to_empty(device='cpu')
hd = cfg.hidden_size // cfg.num_heads
with torch.no_grad():
    for p in m.parameters(): p.normal_(0, 0.02)
m.rotary_pos_emb.inv_freq = 1.0 / 10000.0 ** (torch.arange(0, hd // 2, 2, dtype=torch.float32) / (hd // 2))
m.eval().requires_grad_(False)
print('params', sum(p.numel() for p in m.parameters()), flush=True)
for dt in (torch.bfloat16, torch.float32):
    mm = m.to(dt)
    for (h, w) in ((288, 512), (352, 640), (480, 640)):
        gh, gw = h // 16, w // 16
        x = torch.randn(gh * gw, 1536).to(dt); g = torch.tensor([[1, gh, gw]])
        n = gh * gw; mac = (302.0e6 + 1.573e6 + 6.816e6) * n + 49152 * n * n
        c, wl = [], []
        with torch.inference_mode():
            for i in range(4 if dt == torch.bfloat16 else 2):
                a, b = time.process_time(), time.perf_counter(); o = mm(x, grid_thw=g).pooler_output
                c.append(time.process_time() - a); wl.append(time.perf_counter() - b)
        c = c[1:]; wl = wl[1:]
        print(f"{dt} {w}x{h} patches={n} merged={o.shape[0]} cpu_time_min={min(c)*1e3:.0f} ms wall_min={min(wl)*1e3:.0f} ms eff={2*mac/min(c)/1e9:.0f} GFLOPS/core", flush=True)
