import numpy as np
r=np.load('/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/prof_gt1114_2600.npz')['rec']
for a in range(0,3270,545): s=r[a:a+545]; print(f'scans {a}-{a+545}: match+solve CPU p50 {1e3*np.median(s[:,2]):.1f} ms, per iteration {1e3*np.median(s[:,2]/np.maximum(s[:,6],1)):.2f} ms, iters {s[:,6].mean():.2f}, cells {int(s[-1,7])}, total p99 {1e3*np.percentile(s[:,4],99):.1f} ms')
