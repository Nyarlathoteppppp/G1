import sys; sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
import torch, types
from torch import nn
from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5RMSNorm
from lingbot_navi.navigation_transformer.model.ego_blocks.full_spatial import FullSpatialModule, SpatialLinear
torch.manual_seed(0)
class Src(nn.Module):
    def __init__(s):
        super().__init__(); s.input_layernorm = Qwen3_5RMSNorm(64); s.mlp = nn.Sequential(nn.Linear(64, 64))
src = Src().to(torch.bfloat16)
mod = FullSpatialModule(src, ['input_layernorm', 'mlp'])
x = torch.randn(1, 10, 64, dtype=torch.bfloat16)
h = mod.input_layernorm(x); y = mod.mlp(h)
print('norm weight', mod.input_layernorm.weight.dtype, '| input', x.dtype, '-> after norm', h.dtype, '-> after SpatialLinear', y.dtype)
print('memory + layer output ->', (x + y).dtype)
# compare FP32-stored weights with BF16-stored linear weights in this exact flow
import copy
bf = copy.deepcopy(mod); print('linear class', type(bf.mlp[0]).__name__, 'stored', bf.mlp[0].weight.dtype); p = bf.mlp[0].weight; p.data = p.data.to(torch.bfloat16)
with torch.no_grad(): d = (bf.mlp(bf.input_layernorm(x)) - y).abs()
print('stored BF16 vs FP32 linear: max abs diff', float(d.max()), '| relative', float(d.max() / y.abs().max()))
