import time, sys, torch
torch.set_num_threads(int(sys.argv[1]))
for dt in (torch.float32, torch.bfloat16):
    a = torch.randn(2048, 2048).to(dt); a @ a
    t = time.perf_counter(); n = 0
    while time.perf_counter() - t < 2: a @ a; n += 1
    dtm = (time.perf_counter() - t) / n
    print(sys.argv[1], dt, f"{dtm*1e3:.1f} ms  {2*2048**3/dtm/1e9:.0f} GFLOPS", flush=True)
print(torch.cpu._is_amx_tile_supported() if hasattr(torch.cpu, '_is_amx_tile_supported') else '', torch.backends.cpu.get_cpu_capability())
