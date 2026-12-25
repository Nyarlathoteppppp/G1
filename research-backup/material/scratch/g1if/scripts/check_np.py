import sys, time, numpy as np, torch
sys.path.insert(0, sys.argv[2])
from g1_policy_np import G1Policy, load_weights
torch.set_num_threads(1)
w = load_weights(sys.argv[1]); print({k: v.shape for k, v in w.items()})
print("saved hidden/cell norm in file:", np.linalg.norm(w["hidden_state"]), np.linalg.norm(w["cell_state"]))
t = torch.jit.load(sys.argv[1]); t.reset_memory(); p = G1Policy(sys.argv[1])
rng = np.random.default_rng(0); e = 0; T = []
for _ in range(3000):
    x = rng.normal(size=47).astype(np.float32)
    a = t(torch.from_numpy(x)[None]).detach().numpy()[0]
    s = time.perf_counter(); b = p(x); T.append(time.perf_counter() - s)
    e = max(e, abs(a - b).max())
print("max |torch-numpy| over 3000 steps:", e, " numpy us p50/p95:", np.percentile(T, [50, 95]) * 1e6)
