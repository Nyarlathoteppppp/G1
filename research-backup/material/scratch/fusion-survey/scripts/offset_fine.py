"""Fine LiDAR-IMU offset sweep. usage: offset_fine.py hr2 <bag> | gt <dir>   (gyro-only deskew, same-scan plane residual)"""
import sys,os,json,tarfile,itertools,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
mode,path,thr,nmax=sys.argv[1],sys.argv[2],float(sys.argv[3]),int(sys.argv[4])
def smooth_clock(ti):
    k=np.arange(len(ti));win=401;d=ti-np.polyval(np.polyfit(k,ti-ti[0],1),k)-ti[0];sm=np.convolve(np.pad(d,(200,200),'edge'),np.ones(win)/win,'valid');return ti-(d-sm)
scans=[]
if mode=='hr2':
    import rosbag1 as rb
    I=np.load('/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'+os.path.basename(path)+'.npz')['I'];ti=I[:,0];w=I[:,2:5];w=w-np.median(w[ti<ti[0]+5],0)
    for tp,ty,tr,b in rb.read(path,topics={'/livox/lidar'}):
        ts,tb,p=rb.livox_custom(b);scans.append((ts+p['offset_time']*1e-9,np.c_[p['x'],p['y'],p['z']].astype('f8'),p['tag'].copy()))
else:
    import numcodecs
    def load(tarp,g,n,rows=None):
        t=tarfile.open(tarp);m=json.loads(t.extractfile(f'{g}/{n}/.zarray').read());shp=m['shape'];ch=m['chunks'];dt=np.dtype(m['dtype']);c=numcodecs.get_codec(m['compressor']);out=np.zeros(shp,dt)
        for idx in itertools.product(*[range((s+x-1)//x) for s,x in zip(shp,ch)]):
            try:b=t.extractfile(f'{g}/{n}/'+'.'.join(map(str,idx))).read()
            except KeyError: continue
            sl=tuple(slice(i*x,min((i+1)*x,s)) for i,x,s in zip(idx,ch,shp));full=np.frombuffer(c.decode(b),dt)
            if full.size==np.prod(ch): out[sl]=full.reshape(ch)[tuple(slice(0,s.stop-s.start) for s in sl)]
        return out
    I=path+'/data/livox_imu.tar';ti=load(I,'livox_imu','timestamp');m=ti>0;ti=ti[m];w=load(I,'livox_imu','ang_vel')[m];w=w-np.median(w[ti<ti[0]+5],0)
    L=path+'/data/livox_points.tar';P=load(L,'livox_points','points');T=load(L,'livox_points','time');V=load(L,'livox_points','valid')[:,0];G=load(L,'livox_points','tag');H=load(L,'livox_points','timestamp')
    print('first scan time field',T[0][:3],T[0][V[0]-1],'header',H[0],'valid',V[:3],'tag nonzero share',np.mean(G[0][:V[0]]!=0))
    for i in range(len(V)):
        n=int(V[i]); 
        if n<1000: continue
        tt=T[i][:n]; tt=tt*1e-9 if tt.max()>1e15 else tt if tt.max()>1e6 else H[i]+(tt if tt.max()<10 else tt*1e-9)
        scans.append((tt,P[i][:n].astype('f8'),G[i][:n]))
tj=smooth_clock(ti);dt=np.diff(tj)
rate=np.array([np.linalg.norm(w[(tj>=s[0].min())&(tj<s[0].max())],axis=1).mean() if ((tj>=s[0].min())&(tj<s[0].max())).sum()>15 else 0 for s in scans])
sel=np.flatnonzero(rate>thr);sel=sel[np.linspace(0,len(sel)-1,min(nmax,len(sel))).astype(int)];print(os.path.basename(path),'scans',len(sel),'mean |w| %.3f'%rate[sel].mean())
offs=np.arange(-6,25,1.0)*1e-3;M=np.zeros((len(sel),len(offs)));rng=np.random.default_rng(0)
for a,s in enumerate(sel):
    t,X,tg=scans[s];r=np.linalg.norm(X,axis=1);m=(r>0.5)&(r<15)&((tg&0x0F)==0);t=t[m];X=X[m];q=rng.choice(len(X),min(2500,len(X)),False)
    j=np.flatnonzero((tj>t.min()-0.05)&(tj<t.max()+0.08));tt=tj[j];ww=w[j];d=np.diff(tt);inc=R.from_rotvec(0.5*(ww[1:]+ww[:-1])*d[:,None]);Q=[R.identity()]
    for x in inc: Q.append(Q[-1]*x)
    Q=R.concatenate(Q);iv=inc.as_rotvec()
    def at(x):
        i=np.clip(np.searchsorted(tt,x,side='right')-1,0,len(tt)-2);return Q[i]*R.from_rotvec(iv[i]*((x-tt[i])/d[i])[:,None])
    for b,o in enumerate(offs):
        Y=(at(np.array([t.max()+o])).inv()*at(t+o)).apply(X);T=cKDTree(Y);_,i=T.query(Y[q],k=21);N=Y[i[:,1:]];c=N.mean(1);C=np.einsum('nki,nkj->nij',N-c[:,None],N-c[:,None])/20;ev,Vv=np.linalg.eigh(C);e=np.abs(((Y[q]-c)*Vv[:,:,0]).sum(1));M[a,b]=np.median(e[ev[:,1]>4e-4])
def best(mu):
    i=np.clip(np.argmin(mu),1,len(mu)-2);A,B,C=mu[i-1],mu[i],mu[i+1];return (offs[i]+0.5e-3*(A-C)/(A-2*B+C)*1.0)*1e3
bs=[best(M[rng.integers(0,len(sel),len(sel))].mean(0)) for _ in range(300)]
print('median residual mm at offsets',dict(zip((offs*1e3).astype(int).tolist(),(M.mean(0)*1e3).round(2).tolist())));print('best offset ms %.2f  bootstrap 95%% CI [%.2f, %.2f]'%(best(M.mean(0)),*np.percentile(bs,[2.5,97.5])))
