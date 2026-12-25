"""Committed 37803c5: supervisor rule as in core/supervisor (not ok, or sigma growth within 5 s > 0.8 m, for 1 s), heading error, gyro bias. SYNTHETIC."""
import sys; sys.path.insert(0,'/home/user/work/audit/wt3'); import wt_gate as W; from wt_gate import *
_core=W._core; orig=_core.Lio
for n,rm in (('syn_floor',40.),('syn_corr',12.),('syn_corrdoor',19.)):
    for leg in (None,1.02):
        o=[]
        for s in range(3):
            rec=[]
            class L2:
                def __init__(s_,c): s_.l=orig(c)
                def __getattr__(s_,k): return getattr(s_.l,k)
                def process(s_,*a):
                    r=s_.l.process(*a); rec.append((r.ok and r.levelled,r.position_sigma,*np.asarray(r.T_world_imu)[:3,:4].ravel(),*r.gyro_bias)); return r
            class C: LioConfig=_core.LioConfig; Lio=L2
            W._core=C; W.run(n,rm,leg=leg,seed=s); a=np.array(rec); g=W.cache[n][0]; N=len(a); T=a[:,2:14].reshape(-1,3,4); i0=int(np.argmax(a[:,0]>0))
            pI=g['p']+g['R']@W.rI; i1=np.minimum(np.arange(N)+1,N-1); te=W.cache[n][1].ts+.1; pt=np.stack([np.interp(te,g['times'],pI[:,k]) for k in range(3)],1)
            R0=g['R'][i1[i0]]@T[i0,:3,:3].T; e=np.linalg.norm((T[:,:,3]-T[i0,:,3])@R0.T+pt[i0]-pt,axis=1)
            Rt=R0@T[:,:3,:3]; yaw=np.degrees(np.unwrap(np.arctan2(Rt[:,1,0],Rt[:,0,0])-np.arctan2(g['R'][i1][:,1,0],g['R'][i1][:,0,0])))
            v=a[:,1]**2; dr=np.array([np.sqrt(max(0,v[i]-v[max(i0,i-50):i+1].min())) if i>=i0 else 0 for i in range(N)]); lost=np.array([i>i0 and (a[i,0]<.5 or dr[i]>.8) for i in range(N)]); c=0; L=-1
            for i in range(N):
                c=c+1 if lost[i] else 0
                if c>=11: L=i; break
            o.append((f'latch t={L/10:.1f}s err {e[L]:.2f}' if L>=0 else 'latch never')+f', end err {e[-1]:.3g} yaw end {yaw[-1]:.1f} deg, max yaw {np.nanmax(np.abs(yaw)):.1f}, slow-only share {np.mean((dr>.35)&~lost):.2f}')
        print(n,rm,'legs',leg is not None,'|',' || '.join(o),flush=True)
