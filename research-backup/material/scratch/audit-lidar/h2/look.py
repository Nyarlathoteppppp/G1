import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
import numpy as np
from seq import align_err
np.set_printoptions(precision=2,suppress=True,linewidth=170)
for sc in ('corr','corrdoor'):
    g=np.load(f'{B}/data/syn_{sc}/gt.npz')
    for md in ('orig','map_same','eskf'):
        T=np.load(f'{B}/out/h2_{sc}_{md}.npz'); e,ang=align_err(T,g); k=np.arange(60,666,55); I=T['info']
        print(sc,md); print('  t(s)     ',T['times'][k]); print('  true x   ',g['p'][k,0]); print('  err x    ',e[k,0]); print('  err z    ',e[k,2]); print('  H_xx     ',I[k,3+3]); print('  H_yy     ',I[k,3+4]); print('  good/m   ',(I[k,1]/np.maximum(I[k,0],1)),' matched',I[k,0]); print('  v_x est  ',T['vf'][k,0]*np.sign(-T['Rf'][0][0,0]) )
        if md=='eskf': print('  sd x (P) ',T['sd'][k,3],' sd v',T['sd'][k,6])
