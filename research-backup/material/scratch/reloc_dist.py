import numpy as np
O='/tmp/claude-0/s/952302915169/scratchpad/reloc/'
for name in ('queries','queries_changed'):
    R=np.load(O+f'eval_{name}.npy'); ok=R[:,3]>0; good=(R[:,6]<0.3)&(R[:,7]<0.1); c,l=R[:,9],R[:,10]
    print(name)
    for lim in (0.2,0.3,0.4,0.5,0.6,0.8,1.0,1.5):
        s=ok&(c<=lim); print(f'  conflict <= {lim:.1f}: right {(s&good).sum():3d} wrong {(s&~good).sum()}', end=' |')
        s=ok&(c/np.maximum(l,1e-3)<=lim/10); print(f'  share <= {lim/10:.2f}: right {(s&good).sum():3d} wrong {(s&~good).sum()}')
    for r in R[ok&~good]: print('  wrong: map %d query %d near %.1f inlier %.3f runner-up %.3f err %.2f m %.2f rad refused %d conflict %.2f common %.2f'%(r[0],r[1],r[2],*r[4:]))
