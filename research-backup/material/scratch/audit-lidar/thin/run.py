"""Thin-wall test: identical forward pass (original LM damping), matching with and without a surfel side check. usage: dataset..."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/thin',B+'/h1']
from harness import *; import surfel4
from scipy.spatial.transform import Rotation
from syn_ate import al
def forward(a,h,side,seed=511,npoints=2600):
    n=len(a.ts); rng=np.random.default_rng(seed); ref=surfel4.Map(.18); D=np.diag([16+1e-8]*3+[.8+1e-8]*3); R,t,v=a.first_R,np.array([0,0,float(h)]),np.zeros(3); Rs=np.zeros((n,3,3)); ts=np.zeros((n,3)); lin=ref.linearize_side if side else ref.linearize; cpu=0
    ins=(lambda X,o: ref.add_from(X,o)) if side else (lambda X,o: ref.add(X))
    for i in range(n):
        f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>.38**2)&(d<19**2)); s=rng.choice(us,min(npoints,len(us)),replace=False)
        if i: dt=a.centers[i]-a.centers[i-1]; R,dv,dp=a.preintegrate(i-1,i,R); R=Rotation.from_matrix(R).as_matrix(); t=t+v*dt+dp; v=v+dv
        prior=t.copy(); xyz,tau=a.compensate(i,f[s],R)
        if i:
            for it in range(6):
                H,b,m,g,e,_=lin(xyz+tau[:,None]*(v@R),R,t,.25 if it<2 else .194,(.047,.031,.022)[min(it,2)]); st=np.linalg.solve(H+D,b); R=Rotation.from_rotvec(st[:3]).as_matrix()@R; t=t+st[3:]
                if np.linalg.norm(st[:3])<.00015 and np.linalg.norm(st[3:])<.0004: break
            v=v+(t-prior)/dt*.72
        else: ins(a.compensate(i,f[us],R)[0]@R.T+t,t)
        if i<10 or a.centers[i]>a.stationary_s-2 or not i%12: ins(xyz@R.T+t+tau[:,None]*v,t)
        Rs[i],ts[i]=R,t
    return Rs,ts,ref.count()
if __name__=='__main__':
    for n in sys.argv[1:]:
        g=np.load(f'{B}/data/{n}/gt.npz'); a=Flight(f'{B}/data/{n}',6,0.0)
        for side in (False,True):
            out=[]
            for sd in (511,512,513): R,t,c=forward(a,1.236,side,sd); e,_=al(t,g['p']); e=np.linalg.norm(e-g['p'],axis=1); out.append((100*np.sqrt((e**2).mean()),100*e.max()))
            print(f'{n:16s} side check {str(side):5s}: ATE rmse cm {[round(x[0],2) for x in out]}  max cm {[round(x[1],2) for x in out]}  cells {c}',flush=True)
