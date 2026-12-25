"""New realtime LIO (repo commit 383f380, compiled module copied, code NOT modified) on this audit's SYNTHETIC scenes. LiDAR pose compared at scan centres."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/rt',B+'/h1']
from harness import *; from capture import imu_samples; import _core
from syn_ate import al
from scipy.spatial.transform import Rotation
rI=np.array([0.0110,0.02329,-0.04412])
def run(n,drop=(),cfg_fn=None):
    a=Flight(f'{B}/data/{n}',6,0.0); ns,imu=imu_samples(f'{B}/data/{n}',{}); ti=(ns-a.t0)*1e-9; c=_core.LioConfig(); T=np.eye(4); T[:3,3]=-rI; c.T_imu_lidar=T
    if cfg_fn: cfg_fn(c)
    L=_core.Lio(c); j=0; N=len(a.ts); P=np.full((N,3),np.nan); RR=np.zeros((N,3,3)); loc=np.full((N,3),np.nan); ok=np.zeros(N,bool); ms=np.zeros(N); nr=np.zeros(N); drop=set(drop)
    for i in range(N):
        t0=a.ts[i]; e=np.searchsorted(ti,t0+.1,side='right')+1; e=min(e,len(ti)); 
        if e>j: L.add_imu_batch(np.c_[ti[j:e],imu[j:e]]); j=e
        if i in drop: continue
        f=a.frame(i); x=f['xyz']; k=np.einsum('ij,ij->i',x,x)>.01; r=L.process(t0,t0+.1,np.ascontiguousarray(x[k],np.float32),np.ascontiguousarray(f['time'][k]*1e-9,np.float32)); ok[i]=r.ok and r.levelled; ms[i]=r.ms_total; loc[i]=r.localizability; nr[i]=r.normalized_rms
        if not r.levelled: continue
        M=L.pose_at(a.centers[i]); 
        if M is not None: M=M@T; P[i]=M[:3,3]; RR[i]=M[:3,:3]
    return a,P,RR,ok,loc,ms,nr
def report(n,**kw):
    g=np.load(f'{B}/data/{n}/gt.npz'); a,P,RR,ok,loc,ms,nr=run(n,**kw); k=np.isfinite(P[:,0])&ok; e,Ra=al(P[k],g['p'][k]); E=np.linalg.norm(e-g['p'][k],axis=1); i0=np.flatnonzero(k)[0]; R0=g['R'][i0]@RR[i0].T; fx=(P[k]-P[i0])@R0.T+g['p'][i0]-g['p'][k]
    return dict(ate=100*np.sqrt((E**2).mean()),mx=100*E.max(),endx=fx[-1,0],maxx=np.abs(fx[:,0]).max(),first_lev=a.centers[i0],ok=ok.mean(),loc=loc,ms=ms,k=k,fx=fx,nr=nr)
if __name__=='__main__':
    np.set_printoptions(precision=3,suppress=True,linewidth=150)
    for n in ('syn_office20','syn_thick06','syn_thick30','syn_office08','syn_officebias'):
        r=report(n); print(f'{n:15s} realtime LIO: ATE {r["ate"]:.2f} cm max {r["mx"]:.2f} cm; levelled from {r["first_lev"]:.1f} s; ms p50/p99 {np.percentile(r["ms"],50):.1f}/{np.percentile(r["ms"],99):.1f}',flush=True)
    for n in ('syn_corr','syn_corrdoor'):
        r=report(n); l=np.sort(r['loc'][r['k']],1); print(f'{n:15s} realtime LIO: end x error {r["endx"]:+.2f} m, max |x error| {r["maxx"]:.2f} m; ok on {100*r["ok"]:.0f}% of scans; worst-direction localizability std p50 {1e3*np.median(l[:,-1]):.1f} mm, mid-corridor {1e3*np.median(l[250:450,-1]):.1f} mm, other dirs {1e3*np.median(l[:,0]):.1f}/{1e3*np.median(l[:,1]):.1f} mm; normalized_rms p50 {np.median(r["nr"][r["k"]]):.2f}',flush=True)
    for L in (10,20,30,50):
        o=[]
        for at in (300,560,900): r=report('syn_officebias',drop=range(at,at+L)); o.append(f'ATE {r["ate"]:.1f} max {r["mx"]:.1f} cm, ok {100*r["ok"]:.0f}%')
        print(f'syn_officebias gap {L/10:.0f} s at t=30/56/90 s:',o,flush=True)
