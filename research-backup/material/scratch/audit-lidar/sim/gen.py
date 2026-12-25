"""Synthesise cloud.cdrbin / imu.cdrbin from a lidar trajectory + OBB scene. SYNTHETIC DATA."""
import sys, pathlib, argparse
H=pathlib.Path(__file__).parent; sys.path[:0]=[str(H),str(H.parent)]
import numpy as np
from scipy.signal import butter, sosfiltfilt
import raycast
from cdr import Writer
PAT=None
def pattern():
    global PAT
    if PAT is None:
        f=H/'pattern.npy'
        if not f.exists():
            a=np.loadtxt('/home/user/ref/fratopa/mid360_simulation_plugin/livox_laser_simulation/scan_mode/mid360-real-centr.csv',delimiter=',',skiprows=1); np.save(f,a[:,1:].astype('f4'))
        a=np.radians(np.load(f).astype('f8')); el=np.pi/2-a[:,1]; PAT=np.stack([np.cos(el)*np.cos(a[:,0]),np.cos(el)*np.sin(a[:,0]),np.sin(el)],1)
    return PAT
class Traj:
    def __init__(s,t,R,p,static=0.0):
        if static>0:
            n=int(round(static/0.002)); t=np.r_[np.arange(n)*0.002,t+static]; R=np.concatenate([np.repeat(R[:1],n,0),R]); p=np.concatenate([np.repeat(p[:1],n,0),p])
        # uniform clock: pose() indexes by q/dt, so labels must be exactly i*dt (fixes a 2 ms lidar/IMU skew in the first version)
        s.dt=0.002; s.t,s.R,s.p=np.arange(len(p))*s.dt,R,p
    def pose(s,q):
        x=(q-s.t[0])/s.dt; i=np.clip(x.astype(int),0,len(s.t)-2); w=(x-i)[:,None]
        R=s.R[i]*(1-w[...,None])+s.R[i+1]*w[...,None]; return R, s.p[i]*(1-w)+s.p[i+1]*w
def imu(tr,rI,times,g=9.80665):
    sos=butter(2,90,fs=500,output='sos'); pI=tr.p+np.einsum('nij,j->ni',tr.R,rI); f=lambda x: sosfiltfilt(sos,x,axis=0)
    a=np.gradient(np.gradient(f(pI),tr.dt,axis=0),tr.dt,axis=0); a[:,2]+=g
    dR=np.einsum('nji,njk->nik',tr.R[:-1],tr.R[1:]); w=np.stack([dR[:,2,1]-dR[:,1,2],dR[:,0,2]-dR[:,2,0],dR[:,1,0]-dR[:,0,1]],1)/2/tr.dt; w=f(np.concatenate([w,w[-1:]])); wt=tr.t+tr.dt/2
    acc=np.einsum('nji,nj->ni',tr.R,a)
    I=lambda T,x: np.stack([np.interp(times,T,x[:,k]) for k in range(3)],1)
    return I(wt,w), I(tr.t,acc)
def make(out,tr,boxes,sig_r=0.02,sig_a=0.1,rI=(0.0110,0.02329,-0.04412),gbias=(0,0,0),abias=(0,0,0),gdrift=(0,0,0),gn=0.0015,an=0.02,imu_stamp_delay=0.0,seed=0,npts=20000,rmax=40.0,save_gt=True,t_end=None,boxes_fn=None):
    rng=np.random.default_rng(seed); P=pattern(); w=Writer(out); T0=1_700_000_000_000_000_000; n=int((min(t_end or 1e9,tr.t[-1])-0.02)/0.1); th=np.zeros(1)
    for k in range(n):
        ts=k*0.1; tt=ts+np.arange(npts)*(0.1/npts); idx=(k*npts+np.arange(npts))%len(P); d=P[idx]
        R,p=tr.pose(tt); d=d+rng.normal(0,np.radians(sig_a),d.shape); d/=np.linalg.norm(d,axis=1)[:,None]
        true_d=P[idx]; D=np.einsum('nij,nj->ni',R,d); D/=np.linalg.norm(D,axis=1)[:,None]
        r,b=raycast.cast(boxes_fn(ts) if boxes_fn else boxes,p,D,0.1,rmax); ok=np.isfinite(r)&(r<rmax-1e-6); r=np.where(ok,r+rng.normal(0,sig_r,npts),0.0)
        w.cloud(T0+int(ts*1e9),(true_d*r[:,None]).astype('f4'),np.full(npts,60.0),np.arange(npts)%4,((tt-ts)*1e9))
    it=np.arange(0.0013,n*0.1+0.05,0.005); it=it[it<tr.t[-1]-0.01]; g,a=imu(tr,np.asarray(rI,float),it); g=g+np.asarray(gbias)+np.outer(it,gdrift)+rng.normal(0,gn,g.shape); a=a+np.asarray(abias)+rng.normal(0,an,a.shape)
    for q,gg,aa in zip(it,g,a): w.imu(T0+int((q+imu_stamp_delay)*1e9),gg,aa)
    w.close()
    c=np.arange(n)*0.1+0.05; R,p=tr.pose(c); np.savez(str(out)+'/gt.npz',times=c,R=R,p=p); return n
