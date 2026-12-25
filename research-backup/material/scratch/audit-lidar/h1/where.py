"""Where along the synthetic office loop does the forward pass pick up its error? plus spread over solver seeds. SYNTHETIC"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
from harness import *; import seq
np.set_printoptions(precision=2,suppress=True,linewidth=190)
data=f'{B}/data/syn_office20'; g=np.load(data+'/gt.npz'); T=np.load(f'{B}/out/syn_office20_traj.npz'); a=Flight(data,6,0.0)
k=np.arange(60,1251,85)
def err(R,t): R0=g['R'][0]@R[0].T; return 100*((t-t[0])@R0.T+g['p'][0]-g['p'][:len(t)])
print('t      ',g['times'][k]); print('p x    ',g['p'][k,0]); print('p y    ',g['p'][k,1])
for nm,Rk,tk in (('fwd','Rf','tf'),('rev','Rr','tr')): e=err(T[Rk],T[tk]); print(nm,'ex cm',e[k,0]); print(nm,'ey cm',e[k,1]); print(nm,'ez cm',e[k,2])
for sd in (511,512,513,514,515):
    X=seq.forward(a,1.236,'orig',seed=sd); e=err(X['Rf'],X['tf']); I=X['info']; print(f'seed {sd}: fwd first-pose-fixed rmse {np.sqrt((e**2).sum(1).mean()):.2f} cm, end {np.linalg.norm(e[-1]):.2f} cm; ex',e[k,0],' ey',e[k,1]); 
    if sd==511: print('   Hxx',I[k,6]); print('   Hyy',I[k,7]); print('   Hzz',I[k,8])
