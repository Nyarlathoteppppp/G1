import numpy as np
O='/tmp/claude-0/s/952302915169/scratchpad/'
def ema(x,dt,tau):
    y=np.zeros_like(x); a=1-np.exp(-dt/tau); s=np.zeros(x.shape[1])
    for i in range(len(x)): s=s+a[i]*(x[i]-s); y[i]=s
    return y
for b in ('run','spin','short_corridor'):
    R=np.load(O+f'raw_{b}.npy'); t=R[:,0]; dt=np.diff(t,prepend=t[0]-0.1); raw=R[:,1:4]; p=R[:,9:12]; vs=np.diff(p,axis=0,prepend=p[:1])/dt[:,None]; legs=vs-raw
    print(b,'raw mean',raw.mean(0).round(3),'std',raw.std(0).round(3),'turn p95',np.percentile(R[:,8],95).round(2))
    for tau in (0.7,1.5,3.0,5.0):
        D=np.linalg.norm(ema(raw,dt,tau)[:,:2],axis=1)[20:]; V=np.linalg.norm(ema(legs,dt,tau)[:,:2],axis=1)[20:]; S=ema(np.linalg.norm(legs[:,:2],axis=1)[:,None],dt,tau)[20:,0]
        print(f'  tau {tau}: |D| p50 {np.median(D):.3f} p95 {np.percentile(D,95):.3f} max {D.max():.3f} | a needed with b=.35 of |V|: p99 {np.percentile(D-.35*V,99):.3f} max {(D-.35*V).max():.3f} | with .35 of the mean speed: max {(D-.35*S).max():.3f}')
    # is it a scale error? regress scan velocity on legs velocity in the body frame is not possible here; world frame along the direction of travel:
    m=np.linalg.norm(vs[:,:2],axis=1)>0.3; u=vs[m,:2]/np.linalg.norm(vs[m,:2],axis=1)[:,None]
    print('  legs/scan speed along travel',np.median((legs[m,:2]*u).sum(1)/np.linalg.norm(vs[m,:2],axis=1)).round(3),'| across',np.median(legs[m,0]*-u[:,1]+legs[m,1]*u[:,0]).round(3))
    w=R[:,8]; 
    for a_,b_ in ((0,.2),(.2,.5),(.5,1),(1,3)):
        k=(w>=a_)&(w<b_); 
        if k.sum()>10: print(f'   turn rate {a_}-{b_}: n {k.sum()} raw rms {np.sqrt((raw[k,:2]**2).sum(1).mean()):.3f}')
