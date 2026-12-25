import os, sys, time, json
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
import torch
from torch.nn import functional as F
T = int(os.environ.get('T', '4')); torch.set_num_threads(T)
def best(fn, n=5):
    r = []
    for _ in range(n):
        t = time.perf_counter(); c = time.process_time(); fn(); r.append((time.perf_counter() - t, time.process_time() - c))
    return min(r)
print('load', os.getloadavg(), 'threads', T)
W = torch.randn(9216, 2560)
for dt in (torch.bfloat16, torch.float32):
    w = W.to(dt)
    for n in (350, 2000):
        x = torch.randn(1, n, 2560).to(dt)
        wall, cpu = best(lambda: F.linear(x, w))
        print(f'F.linear 2560->9216 n={n} {dt}: {wall*1e3:.1f} ms wall, {2*n*2560*9216/wall/1e9:.0f} GFLOP/s wall, {2*n*2560*9216/cpu/1e9:.0f} GFLOP/s per cpu-second')
for dt in (torch.bfloat16, torch.float32):
    for n in (1000, 2000, 4000):
        q = torch.randn(1, 16, n, 256).to(dt); k = torch.randn(1, 16, n, 256).to(dt)
        wall, cpu = best(lambda: F.scaled_dot_product_attention(q, k, k), 3)
        m = torch.ones(n, n, dtype=torch.bool); wall2, _ = best(lambda: F.scaled_dot_product_attention(q, k, k, attn_mask=m), 2)
        print(f'SDPA 16x256 n={n} {dt}: no mask {wall*1e3:.0f} ms ({4*n*n*4096/wall/1e9:.0f} GFLOP/s), bool mask {wall2*1e3:.0f} ms')
from transformers.models.qwen3_5 import modeling_qwen3_5 as q35
from transformers.models.qwen3_5.configuration_qwen3_5 import Qwen3_5TextConfig
ck = json.loads(json.load(open(sys.argv[1]))['__metadata__']['lingbotnavi'])
tc = dict(ck['base_config']['text_config']); tc.update(num_hidden_layers=4, layer_types=tc['layer_types'][:4], vocab_size=300000)
c = Qwen3_5TextConfig(**tc); c._attn_implementation = 'sdpa'
layer = q35.Qwen3_5DecoderLayer(c, 0).to(torch.bfloat16).eval(); m = layer.linear_attn
m.causal_conv1d_fn = None; m.chunk_gated_delta_rule = q35.torch_chunk_gated_delta_rule
x = torch.randn(1, 350, 2560).to(torch.bfloat16) * .1
with torch.inference_mode():
    m(hidden_states=x, cache_params=None, attention_mask=None)
    print('GLA mixer L=350: %.0f ms wall / %.0f ms cpu' % tuple(1e3 * v for v in best(lambda: m(hidden_states=x, cache_params=None, attention_mask=None), 3)))
    print('MLP L=350: %.0f ms wall / %.0f ms cpu' % tuple(1e3 * v for v in best(lambda: layer.mlp(x), 3)))
    if '--prof' in sys.argv:
        from torch.profiler import profile, ProfilerActivity
        with profile(activities=[ProfilerActivity.CPU]) as p: m(hidden_states=x, cache_params=None, attention_mask=None)
        print(p.key_averages().table(sort_by='self_cpu_time_total', row_limit=8, max_name_column_width=40))
