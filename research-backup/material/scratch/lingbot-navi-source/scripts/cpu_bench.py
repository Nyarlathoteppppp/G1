"""CPU BF16 timing of the repository's memory encoder stage, one prompt group and the Qwen ViT, with RANDOM weights
(timing only: outputs are meaningless). One stage = local block + global block; the released model has 8 such stages."""
import sys, json, time, os
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
import torch, numpy as np
from dataclasses import replace
torch.set_num_threads(int(os.environ.get('T', '4')))
ck = json.loads(json.load(open(sys.argv[1]))['__metadata__']['lingbotnavi'])
mode = sys.argv[2]
def best(fn, n=3):
    ts = []
    for _ in range(n):
        t = time.perf_counter(); fn(); ts.append(time.perf_counter() - t)
    return min(ts), ts
def fast_init(m):
    for p in m.parameters():
        if p.is_floating_point(): p.data.normal_(0, .02) if p.numel() < 1e7 else p.data.uniform_(-.03, .03)
load = lambda: os.getloadavg()[0]
if mode == 'vit':
    from transformers.models.qwen3_5.configuration_qwen3_5 import Qwen3_5VisionConfig
    from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5VisionModel
    from transformers.initialization import no_init_weights
    c = Qwen3_5VisionConfig(**ck['base_config']['vision_config']); c._attn_implementation = 'sdpa'
    with no_init_weights(): v = Qwen3_5VisionModel(c)
    fast_init(v); print('ViT params %.1f M' % (sum(p.numel() for p in v.parameters()) / 1e6))
    for dtype in (torch.bfloat16, torch.float32):
        v = v.to(dtype).eval(); v.rotary_pos_emb.inv_freq = v.rotary_pos_emb.inv_freq.float()
        for h, w in ((224, 320), (480, 640)):
            g = torch.tensor([[1, h // 16, w // 16]]); x = torch.randn(h // 16 * (w // 16), 3 * 2 * 256)
            with torch.inference_mode():
                v(x, grid_thw=g, return_dict=True)
                b, ts = best(lambda: v(x, grid_thw=g, return_dict=True), 4)
            print(f'ViT {dtype} {w}x{h}: best {b*1e3:.0f} ms, all {[round(t*1e3) for t in ts]}, load {load():.1f}', flush=True)
else:
    from transformers.models.qwen3_5.configuration_qwen3_5 import Qwen3_5TextConfig
    from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5TextModel
    from transformers.initialization import no_init_weights
    from lingbot_navi.navigation_transformer.model.configuration import ModelConfig
    from lingbot_navi.navigation_transformer.model.ego_blocks.backbone import EgoBlockQwen35
    from lingbot_navi.navigation_transformer.model.lora import LoRALinear
    tc = dict(ck['base_config']['text_config']); tc.update(num_hidden_layers=4, layer_types=tc['layer_types'][:4], vocab_size=128)
    c = Qwen3_5TextConfig(**tc); c._attn_implementation = 'sdpa'
    with no_init_weights(): text = Qwen3_5TextModel(c)
    fast_init(text); text = text.to(torch.bfloat16).eval()
    mc = ModelConfig.from_dict({**ck['model_config'], 'full_attention_layers': [3], 'qwen_num_layers': 4, 'enforce_supported_shape': False})
    bb = EgoBlockQwen35(text, mc, spatial_full=True)
    att = text.layers[3].self_attn
    for n in ('q_proj', 'k_proj', 'v_proj', 'o_proj'): setattr(att, n, LoRALinear(getattr(att, n), ('prompt', 'trajectory'), mc))
    for l in text.layers:
        if hasattr(l, 'linear_attn'):
            from transformers.models.qwen3_5 import modeling_qwen3_5 as q
            m = l.linear_attn; m.causal_conv1d_fn = None; m.causal_conv1d_update = q.torch_causal_conv1d_update
            m.chunk_gated_delta_rule = q.torch_chunk_gated_delta_rule; m.recurrent_gated_delta_rule = q.torch_recurrent_gated_delta_rule
    sp = [p for m in (bb.local_blocks, bb.global_spatial_blocks) for p in m.parameters()]
    print('spatial params in one stage %.1f M, dtype %s' % (sum(p.numel() for p in sp) / 1e6, {p.dtype for p in sp}))
    if '--bf16-store' in sys.argv:
        for p in sp: p.data = p.data.to(torch.bfloat16) if p.ndim == 2 else p.data
    sizes = [int(x) for x in sys.argv[3].split(',')]; nblocks = int(sys.argv[4])
    for N in sizes:
        cu = np.linspace(0, N, nblocks + 1).astype(np.int32); mem = torch.randn(1, N, 2560, dtype=torch.bfloat16) * .2; xyz = torch.rand(N, 3) * 10
        with torch.inference_mode():
            box = {}
            def enc(): box['e'] = bb.encode_memory(mem, memory_xyz=xyz, block_cu_seqlens=torch.tensor(cu), block_bounds=tuple(int(i) for i in cu))
            b, ts = best(enc, 2 if N > 3000 else 3)
            print(f'encode 1/8 stage N={N} blocks={nblocks}: best {b:.2f} s -> x8 = {8*b:.1f} s; all {[round(t,2) for t in ts]}, load {load():.1f}', flush=True)
            L = 350; pr = torch.randn(1, L, 2560, dtype=torch.bfloat16) * .2; pos = torch.arange(L).expand(3, 1, L).clone(); im = torch.zeros(L, dtype=torch.bool); im[4:304] = True
            f = lambda: bb.forward_prompt(box['e'], pr, position_ids=pos, current_image_mask=im, image_bounds=(4, 304))
            b, ts = best(f, 3); print(f'   prompt forward L={L} (300 image tokens), 4 of 32 layers: best {b*1e3:.0f} ms -> x8 = {8*b:.2f} s; all {[round(t*1e3) for t in ts]}', flush=True)
