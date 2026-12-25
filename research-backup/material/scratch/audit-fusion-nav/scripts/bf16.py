import time, torch
torch.set_num_threads(4)
from torch.nn.functional import scaled_dot_product_attention as sdpa
P, C = 581, 41832
q = torch.randn(1, 16, P, 64); k = torch.randn(1, 16, C, 64); v = torch.randn(1, 16, C, 64)
x = torch.randn(P, 1024); w = torch.randn(1024, 4096)
for name, dt in (("fp32", torch.float32), ("bf16", torch.bfloat16)):
    Q, K, V, X, W = (t.to(dt) for t in (q, k, v, x, w)); a = []; b = []
    for _ in range(7):
        t = time.perf_counter(); sdpa(Q, K, V); a.append(time.perf_counter() - t)
        t = time.perf_counter(); X @ W; b.append(time.perf_counter() - t)
    a.sort(); b.sort(); print(f"{name}: SDPA 581x41832 {1e3*a[3]:.0f} ms (x24 layers = {24*a[3]:.1f} s); 581x1024@1024x4096 {1e3*b[3]:.1f} ms = {2*P*1024*4096/b[3]/1e9:.0f} GFLOP/s")
print(torch.backends.cpu.get_cpu_capability(), torch.__version__)
