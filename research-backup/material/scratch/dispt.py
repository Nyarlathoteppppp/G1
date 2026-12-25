import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.tests.test_lio import recording, track
np.set_printoptions(precision=3,suppress=True,linewidth=180)
for sc in sys.argv[1:]:
    r=track(recording(sc)); d=np.array([np.linalg.norm(np.asarray(q.dispute)) for q in r['results']])
    i=int(np.argmax(r['disputed'])); print(sc,'first dispute at',i,'conflicts at',np.flatnonzero(r['conflict'])[:40]-i, 'n',int(r['conflict'].sum()))
    for k in range(max(0,i-4),i+14): print(f"{r['t'][k]:.1f} err {r['error'][k,0]:+.3f} disp {d[k]:.3f} v {np.asarray(r['results'][k].velocity)[0]:+.2f} disputed {int(r['disputed'][k])} conflict {int(r['conflict'][k])} sigma {r['sigma'][k]:.3f} matched {r['results'][k].matched} ign {int(r['ignored'][k])}")
