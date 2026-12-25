import sys, time, torch
torch.set_num_threads(1)
p = torch.jit.load(sys.argv[1], map_location="cpu"); p.eval()
print(p); print(p.code)
for n, v in list(p.named_parameters()) + list(p.named_buffers()):
    print(n, tuple(v.shape), v.dtype)
print("methods:", [m for m in dir(p) if "reset" in m or "memory" in m])
print("params:", sum(v.numel() for v in p.parameters()))
x = torch.zeros(1, 47)
with torch.inference_mode():
    for _ in range(200): p(x)
    t = time.perf_counter()
    for _ in range(5000): p(x)
    print("inference us:", (time.perf_counter() - t) / 5000 * 1e6)
