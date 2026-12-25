"""Analytic MAC model for LingBot-Navi (dims from released config / checkpoint headers)."""
import json
# ---- vision tower (config.json vision_config)
D, L, MLP, P, T, C, M, OUT = 1024, 24, 4096, 16, 2, 3, 2, 2560
def vit(h, w):
    gh, gw = h // P, w // P
    n = gh * gw
    lin = L * (4 * D * D + 2 * D * MLP) * n
    att = L * 2 * n * n * D
    emb = C * T * P * P * D * n
    mg = (n // 4) * ((4 * D) ** 2 + 4 * D * OUT)
    return dict(patches=n, tokens=n // 4, lin=lin + emb + mg, att=att, mac=lin + emb + mg + att)
def vit_params():
    block = (D * 3 * D + 3 * D) + (D * D + D) + (D * MLP + MLP) + (MLP * D + D) + 4 * D
    patch = C * T * P * P * D + D
    pos = 2304 * D
    merger = 2 * D + (4 * D) * (4 * D) + 4 * D + 4 * D * OUT + OUT
    return L * block + patch + pos + merger
# ---- local head
W, HL, HF, Q, R = 384, 4, 1536, 10, 16
def head(img_tokens, images):
    vis = img_tokens * images
    n = vis + R + Q
    proj = vis * (OUT * W)
    meta = vis * (6 * W + W * W)
    lin = HL * n * (4 * W * W + 2 * W * HF)
    att = HL * 2 * n * n * W
    return dict(tokens=n, mac=proj + meta + lin + att, proj=proj, lin=lin, att=att)
# ---- language model
H, F, GQ, GV = 2560, 9216, 2048, 4096
gdn = H * (2 * GQ + GV) + H * GV + GV * H + 2 * H * 32
ffn = 3 * H * F
fa = H * (16 * 256 * 2) + 2 * H * 1024 + 16 * 256 * H
def llm(q, kv_mem, q_total=None):
    """MAC for processing q new tokens with kv context = kv_mem + q_total."""
    k = kv_mem + (q_total or q)
    lin = q * (24 * (gdn + ffn) + 8 * (fa + ffn))
    # gated delta rule, sequential form: per token per head 3 * 128*128 (read, write, out) x 32 heads
    gd = q * 24 * 32 * 3 * 128 * 128
    att = 8 * 2 * q * k * 4096
    return dict(lin=lin, gd=gd, att=att, mac=lin + gd + att)
def memory(points, blocks=3):
    n = points + blocks
    lin = n * 16 * (fa + ffn)
    b = n / blocks
    loc = 8 * 2 * blocks * b * b * 4096
    glo = 8 * 2 * n * n * 4096
    return dict(tokens=n, lin=lin, local=loc, glob=glo, mac=lin + loc + glo, kv_bytes_bf16=n * 8 * 2 * 1024 * 2)
if __name__ == '__main__':
    print('ViT params', vit_params())
    G = 1e9
    print('\nresolution patches tokens lin_GMAC att_GMAC total_GMAC GFLOP')
    for h, w in ((288, 512), (352, 640), (416, 640), (480, 640), (480, 848//32*32), (704, 1280), (1056, 1920)):
        v = vit(h, w)
        print(f"{w}x{h} {v['patches']} {v['tokens']} {v['lin']/G:.1f} {v['att']/G:.1f} {v['mac']/G:.1f} {2*v['mac']/G:.1f}")
    v = vit(480, 640)
    print('\nhead')
    for t in (144, 220, 300, 880):
        for im in (1, 6):
            h = head(t, im); print(t, im, h['tokens'], f"{h['mac']/G:.2f} GMAC (att {h['att']/G:.2f}, proj {h['proj']/G:.2f})")
    print('\nmemory encoder')
    for p, meas_thor, meas_a6000 in ((18846, 3.002, 1.859), (37692, 8.014, None), (56538, 15.708, None)):
        m = memory(p)
        fl = 2 * m['mac']
        s = f"{p} lin {m['lin']/1e12:.1f} loc {m['local']/1e12:.1f} glob {m['glob']/1e12:.1f} T MAC total {m['mac']/1e12:.1f} -> {fl/1e12:.1f} TFLOP; KV {m['kv_bytes_bf16']/2**20:.0f} MiB; Thor eff {fl/258.5e12/meas_thor*100:.1f}%"
        if meas_a6000: s += f" A6000 eff {fl/154.8e12/meas_a6000*100:.1f}%"
        print(s)
    print('\nLLM one full pass (prompt q, memory 18849)')
    for q in (60, 360, 420, 500):
        x = llm(q, 18849)
        print(q, f"lin {x['lin']/1e12:.3f} gd {x['gd']/1e12:.3f} att {x['att']/1e12:.3f} total {x['mac']/1e12:.3f} TMAC")
    x = llm(1, 18849, 420); print('single cached token', f"{x['mac']/1e9:.2f} GMAC (att {x['att']/1e9:.2f})")
    print('per-token linear MAC', (24 * (gdn + ffn) + 8 * (fa + ffn)) / 1e9)
    print('GDN state bytes FP32', 24 * 32 * 128 * 128 * 4 / 2**20, 'MiB; KV per prompt token', 8 * 2 * 1024 * 2, 'bytes')
