"""SIMULATION (MuJoCo G1 + unitree_rl_gym policy, produced by audit-lidar agent). Tests whether keyframe choice makes
time-offset projection error coherent and destroys time-offset observability. Central pixel, rigid camera, forward axis (assumption)."""
import numpy as np
np.set_printoptions(precision=3,suppress=True,linewidth=170)
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/g1/lidar_traj.npz'); t,R,p,wL=z['t'],z['R'],z['p'],z['w']
a=0.05112069379; Rm=np.array([[1,0,0],[0,-1,0],[0,0,-1.]])                       # Rx(pi)
Ry=np.array([[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]); Rm=Ry@Rm     # rpy=(pi,a,0) -> Ry(a)Rx(pi)
wb=wL@Rm.T; Rb=R@Rm.T; dt=t[1]-t[0]
vw=np.gradient(p,dt,axis=0); vb=np.einsum('nji,nj->ni',Rb,vw)
C=np.array([[0,-1,0],[0,0,-1],[1,0,0.]])                                               # body -> cam (x right,y down,z fwd)
wc=wb@C.T; vc=vb@C.T; f=600.0
def pix(d): return f*np.c_[-wc[:,1]-vc[:,0]/d, wc[:,0]-vc[:,1]/d]                        # central-pixel image velocity px/s
segs=[('v0.5',6,24),('v0.8',26,40),('v1.0',78,88),('v0.3',98,110)]
rng=np.random.default_rng(0); fc=30.0; sa=1.0; dto=0.02
def stats(s):
    m=s.mean(0); e=s*dto; coh=np.linalg.norm(m)*dto; rms=np.sqrt((e**2).sum(1).mean()); S=((s-m)**2).sum()
    return rms, coh, coh/rms, 1e3*sa/np.sqrt(S) if S>0 else np.inf
for n,a0,b0 in segs:
    for d in (3.0,):
        s=pix(d); k=(t>a0)&(t<b0); sg=s[k]; tg=t[k]; F=np.abs(np.fft.rfft((sg-sg.mean(0))*np.hanning(len(sg))[:,None],axis=0)); fr=np.fft.rfftfreq(len(sg),dt)
        dom=[round(fr[2+np.argmax(F[2:,i])],2) for i in (0,1)]
        print(f'\n[{n}] d={d} m  image speed rms/p95 px/s {np.sqrt((sg**2).sum(1).mean()):.0f}/{np.percentile(np.linalg.norm(sg,axis=1),95):.0f}  dominant freq u,v Hz {dom}')
        res={}
        for trial in range(40):
            o=rng.uniform(0,1/fc); fi=np.searchsorted(tg,np.arange(tg[0]+o,tg[-1]-0.01,1/fc)); q=sg[fi]; sp=np.linalg.norm(q,axis=1); N=len(q)
            K=N//12
            pol={'all 30Hz':np.arange(N),'uniform jittered 1/0.4s':np.array([12*i+rng.integers(12) for i in range(K)]),
                 'stride 12 (0.4 s)':np.arange(rng.integers(12),N,12),'stride 24 (0.8 s)':np.arange(rng.integers(24),N,24),
                 'min-speed per 0.4 s':np.array([12*i+np.argmin(sp[12*i:12*i+12]) for i in range(K)]),
                 'min-speed per 0.8 s':np.array([24*i+np.argmin(sp[24*i:24*i+24]) for i in range(N//24)]),
                 'max-speed per 0.4 s':np.array([12*i+np.argmax(sp[12*i:12*i+12]) for i in range(K)])}
            for name,ix in pol.items(): res.setdefault(name,[]).append(stats(q[ix])+(len(ix),))
        print('policy                      K   rms err px@20ms  coherent px  coherent/rms  CRLB std(dt) ms (1 px/frame, extrinsic rot unknown)')
        for name,v in res.items(): v=np.median(np.array(v),0); print(f'{name:26s}{v[4]:4.0f}   {v[0]:8.2f}      {v[1]:8.2f}     {v[2]:6.2f}      {v[3]:8.3f}')
