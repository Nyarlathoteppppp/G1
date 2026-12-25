"""Run the unmodified LingBot-Navi EgoBlockQwen35 code with tiny random weights and check which prefixes are reusable."""
import sys, time, torch
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
from torch import nn
from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5TextModel, Qwen3_5TextConfig
from transformers.cache_utils import DynamicCache
from lingbot_navi.navigation_transformer.model.configuration import ModelConfig
from lingbot_navi.navigation_transformer.model.ego_blocks import backbone as bb
from lingbot_navi.navigation_transformer.model.attention import dense_attention
from lingbot_navi.navigation_transformer.model.lora import LoRALinear
torch.manual_seed(0); torch.set_num_threads(1); torch.set_default_dtype(torch.float64)
H, L = 64, 8
kinds = (['linear_attention'] * 3 + ['full_attention']) * (L // 4)
tc = Qwen3_5TextConfig(vocab_size=128, hidden_size=H, intermediate_size=160, num_hidden_layers=L, num_attention_heads=4,
                       num_key_value_heads=2, head_dim=256, linear_key_head_dim=16, linear_value_head_dim=16,
                       linear_num_key_heads=4, linear_num_value_heads=4, layer_types=kinds,
                       rope_parameters=dict(rope_type='default', rope_theta=1e7, partial_rotary_factor=0.25, mrope_section=[11, 11, 10], mrope_interleaved=True))
tc._attn_implementation = 'sdpa'
text = Qwen3_5TextModel(tc).double().eval()
cfg = ModelConfig(spatial_feature_dim=H, qwen_hidden_dim=H, qwen_num_layers=L, qwen_num_heads=4, qwen_num_key_value_heads=2,
                  qwen_head_dim=256, full_attention_layers=tuple(i for i, k in enumerate(kinds) if k == 'full_attention'),
                  lora_rank=4, lora_alpha=8, trajectory_lora_rank=4, trajectory_lora_alpha=8, enforce_supported_shape=False)
ego = bb.EgoBlockQwen35(text, cfg, spatial_full=True).double().eval()
for i in cfg.full_attention_layers:                      # same routed projections as ego_blocks/model.py:86
    for n in ('q_proj', 'k_proj', 'v_proj', 'o_proj'):
        setattr(text.layers[i].self_attn, n, LoRALinear(getattr(text.layers[i].self_attn, n), ('prompt', 'trajectory'), cfg).double())
mem = torch.randn(1, 96, H); xyz = torch.randn(96, 3) * 5; cu = torch.tensor([0, 32, 64, 96])
def enc(m): return ego.encode_memory(m, memory_xyz=xyz, block_cu_seqlens=cu)
a, img, b, new = 5, 12, 20, 6
P = a + img + b
emb = torch.randn(1, P + new + 78, H)
def run(memory, n, traj=False):
    m = torch.zeros(n, dtype=torch.bool); m[a:a + img] = True
    t = torch.zeros(n, dtype=torch.bool)
    if traj: t[-78:] = True
    pos = torch.arange(n)[None, None].expand(3, 1, n)
    return ego.forward_prompt(memory, emb[:, :n], position_ids=pos, current_image_mask=m, image_bounds=(a, a + img), trajectory_mask=t)[1]
with torch.inference_mode():
    M = enc(mem)
    short, long_ = run(M, P), run(M, P + new)
    traj = run(M, P + new + 78, True)
    print('A  prefix outputs, prompt vs prompt+text suffix : max|d| = %.2e' % (short - long_[:, :P]).abs().max())
    print('A2 prefix outputs, prompt vs +text+78 trajectory: max|d| = %.2e' % (long_ - traj[:, :P + new]).abs().max())
    # negative control: change one image token -> earlier image tokens must move (bidirectional image span)
    keep = emb[:, a + img - 1].clone(); emb[:, a + img - 1] = torch.randn(H)
    ch = run(M, P); emb[:, a + img - 1] = keep
    print('A3 control, change LAST image token: FIRST image token moves %.2e, text before image %.2e' % ((ch - short)[:, a].abs().max(), (ch - short)[:, :a].abs().max()))

    # B: incremental decoding = memory KV + prompt KV + GatedDeltaNet state
    cache = DynamicCache(config=tc)
    kv = {}
    def step(x, start, first):
        n = x.shape[1]; pos = torch.arange(start, start + n)[None, None].expand(3, 1, n)
        rope = text.rotary_emb(x, pos); pre = iter(M[1]); h = x
        for i, layer in enumerate(text.layers):
            if layer.layer_type == 'full_attention':
                mk, mv = next(pre)
                q, k, v, g = ego._project_attention(layer.self_attn, layer.input_layernorm(h), route='prompt')
                q, k = bb._apply_rotary(q, k, tuple(t.to(q) for t in rope))
                if i in kv: k, v = torch.cat((kv[i][0], k), 2), torch.cat((kv[i][1], v), 2)
                kv[i] = (k, v)
                K, V = torch.cat((mk, k), 2), torch.cat((mv, v), 2)
                out = dense_attention(layer.self_attn, q, K, V, causal=True)
                if first:
                    s = slice(a, a + img)
                    io = dense_attention(layer.self_attn, q[:, :, s], torch.cat((mk, k[:, :, s]), 2), torch.cat((mv, v[:, :, s]), 2), causal=False)
                    out = torch.cat((out[:, :a], io, out[:, a + img:]), 1)
                h = h + ego._project_linear(layer.self_attn.o_proj, out.flatten(2) * g.sigmoid(), route='prompt')
                h = h + layer.mlp(layer.post_attention_layernorm(h))
            else:
                h = h + layer.linear_attn(hidden_states=layer.input_layernorm(h), cache_params=cache, attention_mask=None)
                h = h + layer.mlp(layer.post_attention_layernorm(h))
        return text.norm(h)
    outs = [step(emb[:, :P], 0, True)]
    for t in range(P, P + new): outs.append(step(emb[:, t:t + 1], t, False))
    inc = torch.cat(outs, 1)
    print('B  incremental decode vs official full recompute: max|d| = %.2e (values ~ %.2f)' % ((inc - long_).abs().max(), long_.abs().mean()))

    # C: change only block 3 of the memory; how do the KV of blocks 1-2 react?
    m2 = mem.clone(); m2[:, 64:] = torch.randn(1, 32, H); M2 = enc(m2)
    for s, ((k0, v0), (k1, v1)) in enumerate(zip(M[1], M2[1])):
        print(f'C  stage {s+1}: relative change of K/V of UNCHANGED blocks 1-2 = {((k1-k0)[:,:,:64].norm()/k0[:,:,:64].norm()):.2e} / {((v1-v0)[:,:,:64].norm()/v0[:,:,:64].norm()):.2e}')
    perm = run(M, P); M3 = enc(mem); print('D  same memory encoded twice: max|d| = %.2e' % max((x-y).abs().max() for p, r in zip(M[1], M3[1]) for x, y in zip(p, r)))
