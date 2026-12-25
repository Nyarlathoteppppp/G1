import numpy as np, sys
from scipy.spatial.transform import Rotation
from scipy.signal import butter, sosfiltfilt
np.set_printoptions(precision=3,suppress=True,linewidth=160)
r=np.load(sys.argv[1]); t=r[:,0]; p=r[:,1:4]; q=r[:,[5,6,7,4]]; w_b=r[:,11:14]; cmd=r[:,14:17]
Rb=Rotation.from_quat(q).as_matrix()
# lidar mount (unitree_ros 743b282, g1_29dof_rev_1_0.urdf), waist locked in this 12dof sim
T=np.array([-0.0039635+0.0002835,0.00003,0.044+0.428434]); Rm=Rotation.from_euler('xyz',[np.pi,0.05112069379,0]).as_matrix()
RL=Rb@Rm; pL=p+np.einsum('nij,j->ni',Rb,T); wL=w_b@Rm            # lidar frame rate
np.savez(sys.argv[2],t=t,R=RL,p=pL,w=wL,cmd=cmd)
rI=np.array([0.0110,0.02329,-0.04412])                                  # IMU in cloud frame (Livox manual)
dt=0.002; sos=butter(2,90,fs=500,output='sos')
wf=sosfiltfilt(sos,wL,axis=0); al=np.gradient(wf,dt,axis=0)
pI=pL+np.einsum('nij,j->ni',RL,rI)
aerr=np.cross(al,rI)+np.cross(wf,np.cross(wf,rI))
aL=np.gradient(np.gradient(sosfiltfilt(sos,pL,axis=0),dt,axis=0),dt,axis=0)
segs=[('v0.5',6,24),('v0.8',26,40),('v0.5 turn0.5',42,64),('turn0.8 in place',66,76),('v1.0',78,88),('v0.3',98,110)]
print('segment            |w| rms/p95/max rad/s   |alpha| rms/p95/max rad/s2  |a_lever| rms/p95/max m/s2   lidar lin acc rms/p95/max  z bob pk-pk(mm) roll/pitch pk-pk deg')
rp=Rotation.from_matrix(Rb).as_euler('ZYX',degrees=True)
for n,a,b in segs:
    k=(t>a)&(t<b); f=lambda x:'%.2f/%.2f/%.2f'%(np.sqrt(np.mean(x**2)),np.percentile(x,95),x.max())
    z=pL[k,2]; print(f'{n:18s}',f(np.linalg.norm(wf[k],axis=1)),'  ',f(np.linalg.norm(al[k],axis=1)),'  ',f(np.linalg.norm(aerr[k],axis=1)),'  ',f(np.linalg.norm(aL[k],axis=1)),'  ',round(1e3*(np.percentile(z,99)-np.percentile(z,1)),1),np.round(np.percentile(rp[k,2],99)-np.percentile(rp[k,2],1),2),np.round(np.percentile(rp[k,1],99)-np.percentile(rp[k,1],1),2),'mean speed',np.round(np.linalg.norm(np.diff(pL[k][::50,:2],axis=0),axis=1).sum()/(b-a),2))
# geometric errors if lever ignored but velocity is the lidar-origin velocity
def err(h):
    n=int(round(h/dt)); i=np.arange(3000,len(t)-abs(n)-1,5) if n>0 else np.arange(3000-n,len(t)-1,5)
    d=np.einsum('nij,j->ni',RL[i+n]-RL[i],rI); vrel=np.einsum('nij,nj->ni',RL[i],np.cross(wL[i],rI))
    return np.linalg.norm(d-vrel*h,axis=1), np.linalg.norm(d,axis=1)
for h in (0.05,-0.05,0.1):
    e,d=err(h); print(f'horizon {h*1e3:.0f} ms: |(R1-R0)r - v_rel h| mm rms/p95/max',np.round(1e3*np.array([np.sqrt(np.mean(e**2)),np.percentile(e,95),e.max()]),2),'  |(R1-R0) r| mm',np.round(1e3*np.array([np.sqrt(np.mean(d**2)),np.percentile(d,95),d.max()]),2))
# velocity error seen by IMU-only integration over 0.1 s
i=np.arange(3000,len(t)-51,5); vrel=np.einsum('nij,nj->ni',RL,np.cross(wL,rI)); dv=np.linalg.norm(vrel[i+50]-vrel[i],axis=1); print('delta-v error over 0.1 s m/s rms/p95/max',np.sqrt(np.mean(dv**2)),np.percentile(dv,95),dv.max())
f=np.fft.rfftfreq(9000,dt); k=(t>6)&(t<24); 
for nm,s in (('z',pL[k,2]),('pitch',rp[k,1]),('roll',rp[k,2]),('y',pL[k,1])):
    s=s[:9000]-s[:9000].mean(); F=np.abs(np.fft.rfft(s*np.hanning(9000))); j=np.argsort(F[3:])[::-1][:1]+3; print(nm,'dominant freq Hz',f[j])
