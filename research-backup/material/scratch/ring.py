import numpy as np
d=np.load('/tmp/claude-0/s/952302915169/scratchpad/dbg_table.npz'); D=np.load('/tmp/claude-0/s/952302915169/scratchpad/dbg_start.npz')
f=d['field']; p=d['pose']; c=0.05
print(f.shape, 'pose', p)
import sys
# origin: from the debug file of the same moment is not available, so locate through the shape of the window centre
