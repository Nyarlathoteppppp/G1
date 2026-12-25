import numpy as np, sys
R = np.load("/tmp/claude-0/s/952302915169/scratchpad/design/audit/counter.npy")
for s, t, w in ((1010, 28.22, "w2"), (1026, 34.70, "w2"), (1036, 24.07, "w0")):
    m = (R[:, 0] == s) & (R[:, 1] > t - 6) & (R[:, 1] < t + .1); r = R[m]
    print("seed", s, "contact", t, w)
    for x in r[::2]:
        flag = " <-- differs" if np.hypot(x[7] - x[11], x[8] - x[12]) > .2 else ""
        print(f"  {x[1]:6.2f} ghosts {int(x[2]):3d} nearest {x[3]:4.2f} | recorded {x[4]:5.2f} {x[5]:5.2f} {x[6]:5.2f} | with {x[7]:5.2f} {x[8]:5.2f} {x[9]:5.2f} clr {x[10]:5.2f} | without {x[11]:5.2f} {x[12]:5.2f} {x[13]:5.2f} clr {x[14]:5.2f} | walker {x[15]:.2f} m{flag}")
