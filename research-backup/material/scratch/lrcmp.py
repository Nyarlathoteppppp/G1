import sys, numpy as np
from scipy.spatial import cKDTree
O='/tmp/claude-0/s/952302915169/scratchpad/'
z={k:np.load(O+f'lr_{k}.npz') for k in sys.argv[1:]}
for k,d in z.items(): print(k,{n:d[n].shape for n in d.files})
