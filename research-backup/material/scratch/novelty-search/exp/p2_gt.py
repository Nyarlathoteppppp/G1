"""REAL public data (GrandTour, ANYmal quadruped, MID-360 built-in IMU, NOT a G1). Rotation-only image speed at camera timestamps."""
import sys, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp')
from load import zarr1
r='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/2024-11-11-16-14-23/'
def q2R(w,x,y,z): return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
R_bi=q2R(0.9999514279010147,-0.007862897821623277,0.0001266741714154213,-0.005941433347507674)
R_bc=q2R(0.4970495903927929,-0.499305922637098,-0.5005829735777374,-0.5030427286761467)
w=zarr1(r+'livox_imu/ang_vel'); t=zarr1(r+'livox_imu/timestamp'); w=w-np.median(w[:400],0); wc=w@R_bi.T@R_bc; f=600.0
s=f*np.c_[-wc[:,1],wc[:,0]]; t0=t[0]; t=t-t0
rng=np.random.default_rng(0); dto=0.02; sa=1.0
sm=np.convolve((s**2).sum(1),np.ones(200)/200,'same')**.5
walk=sm>40; print('walking fraction',round(walk.mean(),2))
# contiguous walking windows of 10 s
W=[i for i in range(0,len(t)-2000,2000) if walk[i:i+2000].mean()>0.95]
print('10-s walking windows',len(W))
fr=np.fft.rfftfreq(2000,1/200.); P=sum(np.abs(np.fft.rfft((s[i:i+2000]-s[i:i+2000].mean(0))*np.hanning(2000)[:,None],axis=0))**2 for i in W)
for a,nm in ((0,'u (yaw)'),(1,'v (pitch)')): j=np.argsort(P[5:,a])[::-1][:4]+5; print('spectral peaks',nm,np.round(fr[j],2))
def stats(q):
    m=q.mean(0); e=q*dto; rms=np.sqrt((e**2).sum(1).mean()); S=((q-m)**2).sum(); return rms,np.linalg.norm(m)*dto,np.linalg.norm(m)*dto/rms,1e3*sa/np.sqrt(S)
for cam in ('hdr_front','zed2i_left_images'):
    tc=zarr1(r+cam+'/timestamp')-t0; sc=np.c_[np.interp(tc,t,s[:,0]),np.interp(tc,t,s[:,1])]; fps=1/np.median(np.diff(tc))
    print(f'\n{cam} {fps:.1f} Hz   (median over {len(W)} windows of 10 s)')
    out={}
    for i in W:
        k=(tc>t[i])&(tc<t[i]+10); q=sc[k]; sp=np.linalg.norm(q,axis=1); N=len(q); g=int(round(fps*0.8)); K=N//g
        pol={'all':np.arange(N),'uniform jittered 1/0.8s':np.array([g*j+rng.integers(g) for j in range(K)]),'min-speed per 0.8 s':np.array([g*j+np.argmin(sp[g*j:g*j+g]) for j in range(K)]),'max-speed per 0.8 s':np.array([g*j+np.argmax(sp[g*j:g*j+g]) for j in range(K)])}
        for st in range(int(fps*0.4),int(fps*1.4)+1): pol[f'stride {st/fps:.2f}s']=np.arange(rng.integers(st),N,st)
        for n,ix in pol.items(): out.setdefault(n,[]).append(stats(q[ix])+(len(ix),))
    print('policy                      K  rms px@20ms  coherent px  coherent/rms  CRLB(dt) ms')
    for n,v in out.items(): v=np.median(np.array(v),0); print(f'{n:26s}{v[4]:4.0f}  {v[0]:8.2f}   {v[1]:8.2f}      {v[2]:6.2f}      {v[3]:7.3f}')
