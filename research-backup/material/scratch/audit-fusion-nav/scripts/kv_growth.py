"""Memory and copy cost of map2/port CpuKV versus a preallocated ring buffer. Random tensors, one layer."""
import sys, time, importlib.util
sys.path.insert(0, "/home/user/robbyant/lingbot-map-v2")
import torch
from torch.nn.functional import scaled_dot_product_attention as sdpa
spec = importlib.util.spec_from_file_location("cpu_infer", "/home/user/G1/map2/port/cpu_infer.py")
mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
torch.set_num_threads(4)
torch.manual_seed(0)
P, S, H, D = 576, 5, 16, 64

class Ring:
    """Same visible set as CpuKV. Order of keys is irrelevant because RoPE is already applied to K."""
    def __init__(self, scale, window, cap):
        self.scale, self.window = scale, window
        self.k = torch.empty(1, H, (scale + window) * P + cap * S, D)
        self.v = torch.empty_like(self.k)
        self.n = 0
        self.base = (scale + window) * P
    def write(self, k, v):
        n = self.n
        slot = n if n < self.scale + self.window else self.scale + (n - self.scale) % self.window
        # special tokens are packed right-to-left from the patch region so the live range stays contiguous
        a = slot * P
        self.k[0, :, a:a + P] = k[S:].transpose(0, 1); self.v[0, :, a:a + P] = v[S:].transpose(0, 1)
        b = self.base + n * S
        self.k[0, :, b:b + S] = k[:S].transpose(0, 1); self.v[0, :, b:b + S] = v[:S].transpose(0, 1)
        self.n += 1
    def run(self, q):
        n = self.n
        if n >= self.scale + self.window:
            return sdpa(q, self.k[:, :, :self.base + n * S], self.v[:, :, :self.base + n * S])
        # before the window fills, attend to the two live ranges (cat only while small)
        k = torch.cat((self.k[:, :, :n * P], self.k[:, :, self.base:self.base + n * S]), 2)
        v = torch.cat((self.v[:, :, :n * P], self.v[:, :, self.base:self.base + n * S]), 2)
        return sdpa(q, k, v)

kv = mod.CpuKV(layers=1, scale=8, window=64)
ring = Ring(8, 64, 400)
def size(kv):
    p = sum(t.numel() for t in kv.patches[0]) * 4
    s = sum(t.numel() for t in kv.specials[0]) * 4
    return p, s
rows = []
for i in range(300):
    k = torch.randn(P + S, H, D); v = torch.randn(P + S, H, D)
    kv.begin(); kv.write(0, k, v); ring.write(k, v)
    if i in (8, 20, 71, 72, 150, 299):
        q = torch.randn(P + S, H, D)
        t = []
        for _ in range(3):
            a = time.perf_counter()
            chunks = kv._pages(0) + kv.specials[0] + [kv.pending[0][1]]
            K, V = torch.cat(chunks, dim=1).transpose(1, 2)
            b = time.perf_counter()
            o1 = sdpa(q.transpose(0, 1).unsqueeze(0), K.unsqueeze(0), V.unsqueeze(0))
            c = time.perf_counter()
            o2 = ring.run(q.transpose(0, 1).unsqueeze(0))
            d = time.perf_counter()
            t.append((b - a, c - b, d - c))
        t = sorted(t, key=sum)[1]
        err = (o1 - o2).abs().max().item()
        kv.commit(); p, s = size(kv)
        rows.append((i + 1, p, s, *t, err))
        del K, V, o1, o2
    else:
        kv.commit()
print("frames  patchKV_24L_GB  specialKV_24L_MB  cat_24L_ms  sdpa_24L_ms  ring_sdpa_24L_ms  max|diff|")
for n, p, s, a, b, c, e in rows:
    print(f"{n:6d}  {p*24/1e9:14.2f}  {s*24/1e6:16.1f}  {a*24e3:10.0f}  {b*24e3:11.0f}  {c*24e3:16.0f}  {e:.1e}")
