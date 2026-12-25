import sys,os,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import rosbag1 as rb
np.set_printoptions(precision=4,suppress=True,linewidth=160)
path=sys.argv[1]; name=os.path.basename(path)
cnt={};typ={};first={};last={}
I=[];Trec=[];scan=[];tag=np.zeros(256,int);J=[];rng_hist=np.zeros(8,int);edges=[0,1e-6,0.1,0.3,0.5,1,2,5,1e9]
near=[];lidar_iv=[]
for tp,ty,t,b in rb.read(path):
    cnt[tp]=cnt.get(tp,0)+1;typ[tp]=ty;first.setdefault(tp,t);last[tp]=t
    if ty=='sensor_msgs/Imu':
        ti,w,a=rb.imu(b);I.append((ti,t)+w+a)
    elif ty.endswith('CustomMsg'):
        ts,tb,p=rb.livox_custom(b)
        r=np.sqrt(p['x'].astype('f8')**2+p['y'].astype('f8')**2+p['z'].astype('f8')**2)
        tag+=np.bincount(p['tag'],minlength=256)
        rng_hist+=np.histogram(r,edges)[0]
        scan.append((ts,t,len(p),p['offset_time'].min()*1e-9,p['offset_time'].max()*1e-9,(np.diff(p['offset_time'].astype('i8'))<0).sum(),(r<1e-6).sum(),((r>0.05)&(r<0.5)).sum(),tb*1e-9))
        if len(near)<400 and len(scan)%5==0:
            m=(r>0.05)&(r<0.8); near.append(np.c_[p['x'][m],p['y'][m],p['z'][m]])
    elif ty=='sensor_msgs/JointState': J.append(rb.jointstate(b)[0])
print('==',name)
for k in cnt: print(f'  {k:22s} {typ[k]:34s} n={cnt[k]:7d} dur={last[k]-first[k]:8.2f}s rate={cnt[k]/(last[k]-first[k]+1e-9):8.2f}Hz')
I=np.array(I);t=I[:,0];w=I[:,2:5];a=I[:,5:8]
dt=np.diff(t);print('IMU dt ms: median %.3f p99 %.3f max %.3f  gaps>7.5ms %d  nonmonotonic %d'%(np.median(dt)*1e3,np.percentile(dt,99)*1e3,dt.max()*1e3,(dt>0.0075).sum(),(dt<=0).sum()))
print('IMU rec-stamp latency ms p1/50/99/max',np.percentile((I[:,1]-t)*1e3,[1,50,99,100]))
wn=np.linalg.norm(w,axis=1);an=np.linalg.norm(a,axis=1)
q=[50,90,95,99,99.9,100]
print('|gyro| rad/s pct',q,np.percentile(wn,q)); print('|gyro| deg/s',np.degrees(np.percentile(wn,q)))
print('|acc| g      pct',q,np.percentile(an,q),'median static-first1s',np.median(an[t<t[0]+1]))
for i,ax in enumerate('xyz'):
    print(ax,'gyro min/max rad/s %.3f %.3f'%(w[:,i].min(),w[:,i].max()),' acc min/max g %.4f %.4f'%(a[:,i].min(),a[:,i].max()),' n at |acc| max(±0.001): %d'%((np.abs(np.abs(a[:,i])-np.abs(a[:,i]).max())<1e-3).sum()),' n |acc|>3.9g %d  >7.9g %d'%((np.abs(a[:,i])>3.9).sum(),(np.abs(a[:,i])>7.9).sum()))
u=np.unique(np.abs(a.round(7)));d=np.diff(u);d=d[d>1e-7];print('acc LSB g ~ %.7f => full scale if int16: +/-%.2f g'%(np.median(d[d<np.percentile(d,60)]),np.median(d[d<np.percentile(d,60)])*32768))
ug=np.unique(np.abs(w.round(8)));dg=np.diff(ug);dg=dg[dg>1e-8];lsb=np.min(dg[dg>5e-7]) if (dg>5e-7).any() else 0;print('gyro min step rad/s',lsb,' => +/-',np.degrees(lsb*32768),'dps')
# spectrum of |acc|
fs=1/np.median(dt);x=an-an.mean();n=len(x);seg=1024;P=0
for s in range(0,n-seg,seg//2): P=P+np.abs(np.fft.rfft(x[s:s+seg]*np.hanning(seg)))**2
f=np.fft.rfftfreq(seg,1/fs);k=np.argsort(P)[::-1][:6];print('acc-norm spectral peaks Hz',f[k],' energy share >20Hz %.2f >50Hz %.2f'%(P[f>20].sum()/P.sum(),P[f>50].sum()/P.sum()))
S=np.array(scan);print('LiDAR scans',len(S),'pts/scan med',np.median(S[:,2]),' offset span ms med',np.median(S[:,4]-S[:,3])*1e3,' max',(S[:,4]-S[:,3]).max()*1e3,' nonmonotone pts/scan',np.median(S[:,5]))
ds=np.diff(S[:,0]);print('scan period ms med %.3f max %.3f'%(np.median(ds)*1e3,ds.max()*1e3),' header-timebase s',np.median(S[:,0]-S[:,8]))
print('LiDAR rec latency ms (record - stamp) p1/50/99/max',np.percentile((S[:,1]-S[:,0])*1e3,[1,50,99,100]))
print('IMU first - LiDAR first stamp s',t[0]-S[0,0])
N=S[:,2].sum();print('no-return %.3f  range(0.05,0.5) %.4f'%(S[:,6].sum()/N,S[:,7].sum()/N));print('range hist',dict(zip(['0','<0.1','<0.3','<0.5','<1','<2','<5','>5'],(rng_hist/N).round(4))))
tt={hex(i):round(float(c/N),5) for i,c in enumerate(tag) if c};print('tag share',tt)
adh=sum(c for i,c in enumerate(tag) if i&0x03);dust=sum(c for i,c in enumerate(tag) if i&0x0C);oth=sum(c for i,c in enumerate(tag) if i&0x30)
print('adhesion bits set %.4f dust %.4f other %.4f'%(adh/N,dust/N,oth/N)); keep=[((i&0x30)==0x10) or ((i&0x30)==0) for i in range(256)];print('kept by FAST-LIO tag rule %.4f; of these with adhesion bits %.4f'%(tag[keep].sum()/N,sum(tag[i] for i in range(256) if keep[i] and i&3)/max(1,tag[keep].sum())))
# rotation within one scan and pixel shift for time error
from itertools import accumulate
rot=[]
for s0,s1 in zip(S[:-1,0],S[1:,0]):
    m=(t>=s0)&(t<s1);
    if m.sum()>5: rot.append(np.linalg.norm((w[m]).sum(0))*np.median(dt))
print('net rotation per 0.1 s scan deg p50/95/99/max',np.degrees(np.percentile(rot,[50,95,99,100])))
for fx,lab in((615,'640x480 fx~615'),(920,'1280x720 fx~920')):
    print(lab,'px error per 1 ms time offset at |w| p50/p95/p99:',(np.percentile(wn,[50,95,99])*fx*1e-3).round(2),' rolling shutter 20ms:',(np.percentile(wn,[50,95,99])*fx*20e-3).round(1))
np.savez('/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'+name+'.npz',I=I,S=S,near=np.concatenate(near) if near else np.zeros((0,3)))
if J: J=np.array(J);print('joint state median dt ms',np.median(np.diff(J))*1e3,'max',np.diff(J).max()*1e3)
