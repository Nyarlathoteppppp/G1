"""H2-B. Forward pass with ORIGINAL matching, three ways to use the prior. modes: orig | map_same | eskf"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2']
from harness import *; import surfel2
from scipy.spatial.transform import Rotation
rotm=lambda r: Rotation.from_rotvec(r).as_matrix(); rotv=lambda M: Rotation.from_matrix(M).as_rotvec()
def skew(a): return np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
G=np.array([0,0,9.80665])
def forward(a,height,mode,npoints=2600,vsize=0.18,sig=0.0316,s_th=5e-4,s_v=0.03,s_p=0.002,nmax=None,seed=511,progress=False):
    n=len(a.ts) if nmax is None else min(nmax,len(a.ts)); rng=np.random.default_rng(seed); ref=surfel2.Map(vsize)
    Rs=np.zeros((n,3,3)); ts=np.zeros((n,3)); vs=np.zeros((n,3)); info=np.zeros((n,9)); sd=np.zeros((n,9)); cells=np.zeros(n,int)
    R,t,v=a.first_R,np.array([0,0,float(height)]),np.zeros(3); D=np.diag([16.+1e-8]*3+[.8+1e-8]*3); P=np.diag([1e-4**2]*3+[1e-3**2]*3+[0.01**2]*3); Q=np.diag([s_th**2]*3+[s_p**2]*3+[s_v**2]*3)
    for i in range(n):
        f=a.frame(i); d=np.einsum('ij,ij->i',f['xyz'],f['xyz']); us=np.flatnonzero((d>0.38**2)&(d<19**2)); s=rng.choice(us,min(npoints,len(us)),replace=False)
        if i:
            dt=a.centers[i]-a.centers[i-1]; R,dv,dp=a.preintegrate(i-1,i,R); R=Rotation.from_matrix(R).as_matrix(); t=t+v*dt+dp; v=v+dv
            F=np.eye(9); F[3:6,6:9]=np.eye(3)*dt; F[6:9,0:3]=-skew(dv+G*dt); F[3:6,0:3]=-skew(dp+.5*G*dt*dt); P=F@P@F.T+Q
        t0,R0,v0=t.copy(),R.copy(),v.copy(); xyz,tau=a.compensate(i,f[s],R)
        if i:
            Pi=np.linalg.inv(P); 
            for it in range(6):
                q=xyz+tau[:,None]*(v@R); H,b,m,g,e,_=ref.linearize(q,R,t,0.25 if it<2 else 0.194,(0.047,0.031,0.022)[min(it,2)])
                if mode=='orig': st=np.linalg.solve(H+D,b); sv=None
                elif mode=='map_same': st=np.linalg.solve(H+D,b-D@np.r_[rotv(R@R0.T),t-t0]); sv=None
                else:
                    A=Pi.copy(); A[:6,:6]+=H/sig**2; r=-Pi@np.r_[rotv(R@R0.T),t-t0,v-v0]; r[:6]+=b/sig**2; x=np.linalg.solve(A,r); st=x[:6]; sv=x[6:]
                R=rotm(st[:3])@R; t=t+st[3:]; 
                if sv is not None: v=v+sv
                if np.linalg.norm(st[:3])<0.00015 and np.linalg.norm(st[3:])<0.0004: break
            if mode=='eskf': P=np.linalg.inv(A); P=.5*(P+P.T)
            else: v=v+(t-t0)/dt*0.72
            info[i]=[m,g,e,*np.diag(H)]; sd[i]=np.sqrt(np.diag(P))
            if i>5 and g<len(s)*.25: print('LOST at',i); break
        else: ref.add(a.compensate(i,f[us],R)[0]@R.T+t)
        if i<10 or a.centers[i]>a.stationary_s-2 or not i%12: ref.add(xyz@R.T+t+tau[:,None]*v)
        Rs[i],ts[i],vs[i]=R,t,v; cells[i]=ref.count()
    return dict(times=a.centers[:n],Rf=Rs,tf=ts,vf=vs,info=info,sd=sd,cells=cells)
def align_err(T,g):
    """error in the map frame fixed by the first pose (no trajectory alignment): what an online system would report"""
    R0=g['R'][0]@T['Rf'][0].T; p=(T['tf']-T['tf'][0])@R0.T+g['p'][0]; return p-g['p'][:len(p)], np.degrees(np.linalg.norm(rotv(np.einsum('ij,njk->nik',R0,T['Rf'])@np.transpose(g['R'][:len(p)],(0,2,1))),axis=1))
if __name__=='__main__':
    np.set_printoptions(precision=3,suppress=True,linewidth=150); data,st,h,out=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),sys.argv[4]; modes=sys.argv[5].split(',') if len(sys.argv)>5 else ['orig','map_same','eskf']
    a=Flight(data,st,0.0); g=np.load(data+'/gt.npz') if (pathlib.Path(data)/'gt.npz').exists() else None; res={}
    if 'orig' in modes and g is not None:
        f=solve(a,surfel(),h,2600,.18); T=dict(Rf=f['R'],tf=f['t']); e,ang=align_err(T,g); print('ORIGINAL solve():      final err xyz (m)',e[-1],' max |ex|',np.abs(e[:,0]).max(),' rmse',np.sqrt((e**2).sum(1).mean()),' max ang deg',ang.max())
    for md in modes:
        T=forward(a,h,md); np.savez(out+f'_{md}.npz',**T)
        if g is not None: e,ang=align_err(T,g); print(f'{md:10s} forward():  final err xyz (m)',e[-1],' max |ex|',np.abs(e[:,0]).max(),' max|ey|,|ez|',np.abs(e[:,1]).max(),np.abs(e[:,2]).max(),' rmse',np.sqrt((e**2).sum(1).mean()),' max ang deg',ang.max())
