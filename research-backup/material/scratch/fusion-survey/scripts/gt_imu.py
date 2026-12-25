import sys,os,tarfile,json,numpy as np,io
import numcodecs
def load(tarp,group,name):
    t=tarfile.open(tarp);meta=json.loads(t.extractfile(f'{group}/{name}/.zarray').read())
    shp=meta['shape'];ch=meta['chunks'];dt=np.dtype(meta['dtype']);comp=numcodecs.get_codec(meta['compressor']) if meta['compressor'] else None
    out=np.zeros(shp,dt);nd=len(shp)
    import itertools
    for idx in itertools.product(*[range((s+c-1)//c) for s,c in zip(shp,ch)]):
        k=f'{group}/{name}/'+'.'.join(map(str,idx))
        try: b=t.extractfile(k).read()
        except KeyError: continue
        a=np.frombuffer(comp.decode(b) if comp else b,dt).reshape(ch)
        sl=tuple(slice(i*c,min((i+1)*c,s)) for i,c,s in zip(idx,ch,shp));out[sl]=a[tuple(slice(0,x.stop-x.start) for x in sl)]
    return out
p=sys.argv[1]
print(json.loads(tarfile.open(p+'/data/livox_imu.tar').extractfile('livox_imu/.zattrs').read()))
g='livox_imu';T=load(p+'/data/livox_imu.tar',g,'timestamp');a=load(p+'/data/livox_imu.tar',g,'lin_acc');w=load(p+'/data/livox_imu.tar',g,'ang_vel')
m=T>0;T=T[m];a=a[m];w=w[m];print('n',len(T),'dur',T[-1]-T[0],'rate',len(T)/(T[-1]-T[0]))
an=np.linalg.norm(a,axis=1);sc=np.median(an);print('median |a|',sc);G=9.80665 if sc>5 else 1.0;a=a/G;an=an/G;wn=np.linalg.norm(w,axis=1)
q=[50,95,99,99.9,100];print('|w| rad/s',np.percentile(wn,q).round(3));print('|a| g',np.percentile(an,q).round(3))
for i,x in enumerate('xyz'): print(x,'acc g min %.4f max %.4f  n(|a|>3.99)=%d'%(a[:,i].min(),a[:,i].max(),(np.abs(a[:,i])>3.99).sum()))
P=load(p+'/data/prism_position.tar','prism_position','point');tp=load(p+'/data/prism_position.tar','prism_position','timestamp');mm=tp>0;P=P[mm];tp=tp[mm];d=np.linalg.norm(np.diff(P[:,:3],axis=0),axis=1);print('prism n',len(P),'rate',len(P)/(tp[-1]-tp[0]),'path m',d.sum(),'extent',np.ptp(P[:,:3],axis=0))
tc=load(p+'/data/alphasense_front_center.tar','alphasense_front_center','timestamp');tc=tc[tc>0];print('cam n',len(tc),'rate',len(tc)/(tc[-1]-tc[0]))
print('dt imu ms: med',np.median(np.diff(T))*1e3,'p99',np.percentile(np.diff(T),99)*1e3,'max',np.diff(T).max()*1e3)
