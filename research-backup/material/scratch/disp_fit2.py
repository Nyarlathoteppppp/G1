import numpy as np
O='/tmp/claude-0/s/952302915169/scratchpad/'
def ema(x,dt,tau):
    y=np.zeros_like(x); a=1-np.exp(-dt/tau); s=np.zeros(x.shape[1])
    for i in range(len(x)): s=s+a[i]*(x[i]-s); y[i]=s
    return y
for tau in (1.0,1.5,2.0):
    for k in (.15,.2,.25,.3,.35):
        row=[]
        for b in ('run','spin','short_corridor'):
            R=np.load(O+f'raw_{b}.npy'); t=R[:,0]; dt=np.diff(t,prepend=t[0]-0.1); raw=R[:,1:4]; vs=np.diff(R[:,9:12],axis=0,prepend=R[:1,9:12])/dt[:,None]; legs=vs-raw
            D=np.linalg.norm(ema(raw,dt,tau)[:,:3],axis=1)[20:]; S=ema(np.linalg.norm(legs[:,:2],axis=1)[:,None],dt,tau)[20:,0]
            e=D-k*S; row.append((np.percentile(e,99),e.max()))
        a=1.4*max(r[1] for r in row)
        # time until a walk that the scan does not see at all is noticed, speed ramp of 1 s
        res=[]
        for v in (0.3,0.6):
            s=0; tt=0; x=0
            while s<=a+k*s and tt<20: vv=v*min(1,tt); s+=(1-np.exp(-0.1/tau))*(vv-s); x+=vv*0.1; tt+=0.1
            res.append(f'{v} m/s: {tt:.1f} s, {x:.2f} m')
        print(f'tau {tau} k {k}:',' '.join(f'{p:.3f}/{m:.3f}' for p,m in row),f'-> a {a:.3f}',res)
