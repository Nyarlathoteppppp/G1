import numpy as np, sys, glob
R = np.concatenate([np.load(f) for f in sorted(glob.glob("/tmp/claude-0/s/952302915169/scratchpad/design/audit/counter_1*.npy"))])
for a in sys.argv[1:]:
    s, t0, t1 = [float(x) for x in a.split(",")]; r = R[(R[:, 0] == s) & (R[:, 1] > t0) & (R[:, 1] < t1)]; print("seed", int(s))
    for x in r:
        f = " <-- ghosts change it" if np.hypot(x[7] - x[11], x[8] - x[12]) > .2 else ""
        print(f"  {x[1]:6.2f} ghosts {int(x[2]):3d} nearest {x[3]:4.2f} | recorded {x[4]:5.2f} {x[5]:5.2f} {x[6]:5.2f} | with {x[7]:5.2f} {x[8]:5.2f} {x[9]:5.2f} clr {x[10]:5.2f} | without {x[11]:5.2f} {x[12]:5.2f} {x[13]:5.2f} | walker {x[-1]:.2f} m{f}")
