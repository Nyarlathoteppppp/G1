"""Closure test of the MID-360 IMU delay on GrandTour (all stamps PTP/hardware based).
Convention: lag(A->B)=d means an event stamped t in A is stamped t+d in B."""
import sys,os,json,tarfile,itertools,numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
import numcodecs
D=sys.argv[1]+'/data/'
def load(tarp,g,n):
    t=tarfile.open(tarp);m=json.loads(t.extractfile(f'{g}/{n}/.zarray').read());shp=m['shape'];ch=m['chunks'];dt=np.dtype(m['dtype']);c=numcodecs.get_codec(m['compressor']);out=np.zeros(shp,dt)
    for idx in itertools.product(*[range((s+x-1)//x) for s,x in zip(shp,ch)]):
        try:b=t.extractfile(f'{g}/{n}/'+'.'.join(map(str,idx))).read()
        except KeyError: continue
        sl=tuple(slice(i*x,min((i+1)*x,s)) for i,x,s in zip(idx,ch,shp));full=np.frombuffer(c.decode(b),dt)
        if full.size==np.prod(ch): out[sl]=full.reshape(ch)[tuple(slice(0,s.stop-s.start) for s in sl)]
    return out
def imu(n):
    t=load(D+n+'.tar',n,'timestamp');w=load(D+n+'.tar',n,'ang_vel');m=t>0;t=t[m];w=w[m];o=np.argsort(t);t=t[o];w=w[o];k=np.arange(len(t));d=t-np.polyval(np.polyfit(k,t-t[0],1),k)-t[0]
    win=2*(int(1.0/np.median(np.diff(t)))//2)+1;sm=np.convolve(np.pad(d,(win//2,win//2),'edge'),np.ones(win)/win,'valid');gap=np.diff(t).max();print(n,'n',len(t),'rate %.1f Hz'%(len(t)/(t[-1]-t[0])),'max gap ms %.1f'%(gap*1e3));tt=t-(d-sm) if gap<0.02 else t
    return tt,w-np.median(w[t<t[0]+5],0)
S={n:imu(n) for n in('livox_imu','cpt7_imu','adis_imu','stim320_imu')}
f=1000.;t0=max(s[0][0] for s in S.values())+0.5;t1=min(s[0][-1] for s in S.values())-0.5;g=np.arange(t0,t1,1/f)
def lp(x,n=25): k=np.hanning(n);k/=k.sum();return np.stack([np.convolve(x[:,i],k,'same') for i in range(3)],1)
W={n:lp(np.stack([np.interp(g,s[0],s[1][:,i]) for i in range(3)],1)) for n,s in S.items()}
def fit(A,B,idx,lags=np.arange(-20,21)):
    # find d: B(t+d)=Rot*A(t)
    e=[]
    for d in lags:
        j=idx[(idx+d>=0)&(idx+d<len(A))];a=A[j];b=B[j+d];U,s,Vt=np.linalg.svd(b.T@a);Q=U@np.diag([1,1,np.linalg.det(U@Vt)])@Vt;e.append(np.mean(((b-a@Q.T)**2).sum(1)))
    e=np.array(e);i=np.clip(np.argmin(e),1,len(e)-2);d=lags[i]+0.5*(e[i-1]-e[i+1])/(e[i-1]-2*e[i]+e[i+1]);j=idx[(idx+lags[i]>=0)&(idx+lags[i]<len(A))];a=A[j];b=B[j+lags[i]];U,s,Vt=np.linalg.svd(b.T@a);return d,U@np.diag([1,1,np.linalg.det(U@Vt)])@Vt,np.sqrt(e[i])
act=np.linalg.norm(W['livox_imu'],axis=1);seg=np.array_split(np.arange(len(g)),12);RL={'livox_imu':np.eye(3)}
for a in('cpt7_imu','adis_imu','stim320_imu'):
    all_=np.flatnonzero(act>0.15);d,Q,r=fit(W[a],W['livox_imu'],all_);RL[a]=Q;ds=[fit(W[a],W['livox_imu'],s[act[s]>0.15])[0] for s in seg if (act[s]>0.15).sum()>1500];print('lag(%s->livox_imu) = %+.2f ms ; per-segment mean %+.2f sd %.2f n=%d ; residual %.4f rad/s'%(a,d,np.mean(ds),np.std(ds),len(ds),r))
for a,b in(('cpt7_imu','adis_imu'),('cpt7_imu','stim320_imu')):
    d,_,r=fit(W[a],W[b],np.flatnonzero(act>0.15));print('lag(%s->%s) = %+.2f ms'%(a,b,d))
if len(sys.argv)>2:
    thr=float(sys.argv[2]);nmax=int(sys.argv[3]);L=D+'livox_points.tar';P=load(L,'livox_points','points');T=load(L,'livox_points','time');V=load(L,'livox_points','valid')[:,0];G=load(L,'livox_points','tag')
    tl,wl=S['livox_imu'];sc=[]
    for i in range(len(V)):
        n=int(V[i])
        if n<1000: continue
        t=T[i][:n]*1e-9;m=(tl>=t.min())&(tl<t.max());sc.append((np.linalg.norm(wl[m],axis=1).mean() if m.sum()>15 else 0,i,n))
    sc=np.array(sc);sel=np.flatnonzero(sc[:,0]>thr);sel=sel[np.linspace(0,len(sel)-1,min(nmax,len(sel))).astype(int)];print('deskew scans',len(sel),'mean |w| %.3f'%sc[sel,0].mean())
    offs=np.arange(-12,21,2.0)*1e-3;rng=np.random.default_rng(0);M={n:np.zeros((len(sel),len(offs))) for n in S}
    for a,s in enumerate(sel):
        _,i,n=sc[s].astype(int) if False else (0,int(sc[s,1]),int(sc[s,2]));t=T[i][:n]*1e-9;X=P[i][:n].astype('f8');r=np.linalg.norm(X,axis=1);m=(r>0.5)&(r<15)&((G[i][:n]&0x0F)==0);t=t[m];X=X[m];q=rng.choice(len(X),min(2000,len(X)),False)
        for nme,(tj,wj) in S.items():
            j=np.flatnonzero((tj>t.min()-0.05)&(tj<t.max()+0.08));tt=tj[j];ww=wj[j]@RL[nme].T;d=np.diff(tt);inc=R.from_rotvec(0.5*(ww[1:]+ww[:-1])*d[:,None]);Q=[R.identity()]
            for x in inc: Q.append(Q[-1]*x)
            Q=R.concatenate(Q);iv=inc.as_rotvec()
            def at(x):
                k=np.clip(np.searchsorted(tt,x,side='right')-1,0,len(tt)-2);return Q[k]*R.from_rotvec(iv[k]*((x-tt[k])/d[k])[:,None])
            for b,o in enumerate(offs):
                Y=(at(np.array([t.max()+o])).inv()*at(t+o)).apply(X);KT=cKDTree(Y);_,ii=KT.query(Y[q],k=21);N=Y[ii[:,1:]];c=N.mean(1);C=np.einsum('nki,nkj->nij',N-c[:,None],N-c[:,None])/20;ev,Vv=np.linalg.eigh(C);e=np.abs(((Y[q]-c)*Vv[:,:,0]).sum(1));M[nme][a,b]=np.median(e[ev[:,1]>4e-4])
    def best(mu):
        k=np.polyfit(offs[max(0,np.argmin(mu)-3):np.argmin(mu)+4]*1e3,mu[max(0,np.argmin(mu)-3):np.argmin(mu)+4]*1e3,2);return -k[1]/(2*k[0])
    for nme in S:
        bs=[best(M[nme][rng.integers(0,len(sel),len(sel))].mean(0)) for _ in range(300)];print('lag(lidar->%s) = %+.2f ms  95%% CI [%.2f, %.2f]  min residual %.2f mm'%(nme,best(M[nme].mean(0)),*np.percentile(bs,[2.5,97.5]),M[nme].mean(0).min()*1e3))
