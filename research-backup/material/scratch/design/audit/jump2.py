import numpy as np
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"
# columns: seed, t, walker, distance, dv along, speed error, position error, |cos|, robot speed, yaw rate, hits, speed, age
R = np.load(A + "jump.npy"); b = np.abs(R[:, 4]) > .1
print("large steps", int(b.sum()), "of", len(R), "| in", len(np.unique(R[b, 0])), "runs")
last = None
for r in R[b]:
    if last is not None and r[0] == last[0] and r[1] - last[1] < .35 and r[2] == last[2]: last = r; continue
    k = (R[:, 0] == r[0]) & (R[:, 2] == r[2]) & (R[:, 1] > r[1] - .15) & (R[:, 1] < r[1] + 1.05)
    print(f"seed {int(r[0])} t {r[1]:.1f} walker {int(r[2])} distance {r[3]:.2f} hits {int(r[10])} step {r[4]:+.2f} | speed error over the next second", R[k, 5].round(2).tolist()); last = r
