import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
from harness import *; import seq, seq2, json
out={}
for sc in ('corr','corrdoor'):
    data=f'{B}/data/syn_{sc}'; a=Flight(data,6,0.0); g=np.load(data+'/gt.npz'); vt=np.gradient(g['p'],g['times'],axis=0)
    for sd in range(int(sys.argv[1])):
        rng=np.random.default_rng(100+sd); vb=np.einsum('nji,nj->ni',g['R'],vt)*1.02+rng.normal(0,.05,vt.shape)
        runs={'orig':lambda:seq.forward(a,1.236,'orig',seed=511+sd),'map_same':lambda:seq.forward(a,1.236,'map_same',seed=511+sd),'eskf':lambda:seq.forward(a,1.236,'eskf',seed=511+sd),
              'eskf+gate3':lambda:seq2.forward(a,1.236,kappa=3.0,seed=511+sd),'eskf+gate3+leg':lambda:seq2.forward(a,1.236,kappa=3.0,leg=vb,seed=511+sd),'eskf+gate1.5+leg':lambda:seq2.forward(a,1.236,kappa=1.5,leg=vb,seed=511+sd)}
        for nm,f in runs.items():
            T=f(); e,ang=seq.align_err(T,g); k=np.all(np.abs(T['Rf']).sum((1,2))[:,None]>0,1); m=float(np.abs(e[k][:,0]).max()); out.setdefault(sc+'|'+nm,[]).append((m,float(e[k][-1,0]),float(np.abs(T['vf'][:,0]).max())))
for k,v in out.items(): v=np.array(v); print(f'{k:28s} max|ex| per seed',np.round(v[:,0],2),' final ex',np.round(v[:,1],2),' max|vx est|',np.round(v[:,2],2),flush=True)
