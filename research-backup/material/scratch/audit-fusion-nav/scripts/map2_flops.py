"""Count FLOPs of one online LingBot-Map2 frame on the meta device (no weights, no data)."""
import sys, collections
sys.path.insert(0, "/home/user/robbyant/lingbot-map-v2")
import torch
from torch.nn import functional as F
from torch.utils.flop_counter import FlopCounterMode
from lingbot_map2.models.gcr_base import NativeModel
from lingbot_map2.aggregator.stream import prepare_global
from lingbot_map2.aggregator.base import finish_global, unpack_tokens

with torch.device("meta"):
    m = NativeModel("max", max_frames=1024)
m.eval()
par = {n: sum(p.numel() for p in c.parameters()) for n, c in m.named_children()}
par["vit"] = sum(p.numel() for p in m.aggregator.patch_embed.parameters())
print("params", {k: f"{v/1e6:.1f}M" for k, v in par.items()}, "total", f"{sum(p.numel() for p in m.parameters())/1e6:.1f}M")

agg = m.aggregator
H, W = 288, 512
def one(ctx_tokens, cam_hist):
    res = collections.OrderedDict()
    img = torch.empty(1, 1, 3, H, W, device="meta")
    def count(name, fn):
        with FlopCounterMode(display=False) as c:
            r = fn()
        res[name] = res.get(name, 0) + c.get_total_flops()
        return r
    pix = torch.empty(1, 3, H, W, device="meta")
    patches = count("vit", lambda: agg.patch_embed(pix))
    P = 581
    tokens = torch.empty(1, 1, P, 1024, device="meta")
    feats = {}
    for layer, blk in enumerate(agg.global_blocks):
        fb = agg.frame_blocks[layer]
        # RoPE needs real positions; FLOPs of rotation are negligible, drop it.
        rope, fb.attn.rope = fb.attn.rope, None
        ft = count("frame_blocks", lambda: fb(tokens.reshape(1, P, 1024), pos=None)).reshape(1, 1, P, 1024)
        fb.attn.rope = rope
        def glob():
            x = ft.reshape(1, P, 1024)
            q, k, v = blk.attn.project(blk.norm1(x))
            K = torch.empty(1, 16, ctx_tokens + P, 64, device="meta")
            out = torch.matmul(torch.matmul(q, K.transpose(-1, -2)), K)
            out = out.transpose(1, 2).reshape(1, P, 1024)
            y = x + blk.attn.proj(out)
            return y + blk.mlp(blk.norm2(y))
        def attn_only():
            q = torch.empty(1, 16, P, 64, device="meta")
            K = torch.empty(1, 16, ctx_tokens + P, 64, device="meta")
            return torch.matmul(torch.matmul(q, K.transpose(-1, -2)), K)
        count("global_attention_matmul", attn_only)
        count("global_blocks_total", glob)
        feats[layer] = torch.empty(1, 1, P, 2048, device="meta")
    cache = None
    if cam_hist:
        cache = [{f"{n}_{l}": torch.empty(1, 16, cam_hist, 1, 128, device="meta") for n in "kv" for l in range(4)} for _ in range(4)]
    count("camera_head", lambda: m.camera_head(feats[23], cache))
    try:
        count("depth_head", lambda: m.depth_head([feats[i] for i in (4, 11, 17, 23)], images=img, patch_start_idx=5))
    except Exception as e:
        print("depth head on meta failed:", type(e).__name__, e)
    return res

for label, ctx, cam in [("first online frame (8 kept)", 8*581, 8), ("CPU run end (20 kept)", 20*581, 20),
                        ("window full, 72 kept", 72*576+72*5, 72), ("window full, 1024 committed", 72*576+1024*5, 1024)]:
    r = one(ctx, cam)
    tot = r["vit"] + r["frame_blocks"] + r["global_blocks_total"] + r["camera_head"] + r.get("depth_head", 0)
    print(f"{label:32s} ctx_tokens={ctx:6d} " + " ".join(f"{k}={v/1e9:.0f}G" for k, v in r.items()) + f" | total={tot/1e12:.2f} TFLOP")
# Init batch of 8 frames: 8 frames attend to each other.
