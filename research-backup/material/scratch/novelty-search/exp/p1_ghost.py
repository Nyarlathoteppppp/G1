"""REAL public data (GrandTour 2024-11-11-16-14-23). Characterise the floating lines at z=-0.38 m: Livox tag / intensity, and body-frame geometry."""
import json, os, sys, numpy as np
from numcodecs import get_codec
B='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
valid=zarr1(B+'valid')[:,0].astype(int)
def arr(n): 
    m=json.load(open(B+n+'/.zarray')); return m,get_codec(m['compressor'])
mp,cp=arr('points'); mt,ct=arr('tag'); mi,ci=arr('intensity'); print('tag',mt['shape'],mt['chunks'],mt['dtype'],' intensity',mi['shape'],mi['chunks'],mi['dtype'])
def chunk(n,m,c,k): 
    f=B+n+'/'+'.'.join([str(k)]+['0']*(len(m['shape'])-1)); return np.frombuffer(c.decode(open(f,'rb').read()),m['dtype']).reshape(m['chunks'])
G=[];O=[];GI=[];OI=[];XY=[];per=[]
for k in range(int(np.ceil(len(valid)/mp['chunks'][0]))):
    P=chunk('points',mp,cp,k); t0=k*mp['chunks'][0]
    for i in range(t0,min(t0+mp['chunks'][0],len(valid)),10):
        n=valid[i]; p=P[i-t0,:n]; a=i//mt['chunks'][0]; 
        key=('tag',a); 
        if key not in globals().setdefault('_c',{}): _c.clear(); _c[key]=chunk('tag',mt,ct,a); _c[('int',a)]=chunk('intensity',mi,ci,i//mi['chunks'][0]) if mi['chunks'][0]==mt['chunks'][0] else None
        tg=_c[key][i-a*mt['chunks'][0],:n].reshape(n,-1)[:,0]; it=_c[('int',a)][i-a*mt['chunks'][0],:n].reshape(n,-1)[:,0] if _c[('int',a)] is not None else np.zeros(n)
        r=np.linalg.norm(p,axis=1); m=(r>0.9)&(np.hypot(p[:,0],p[:,1])<2.2)&(np.abs(p[:,2])>0.25)&(np.abs(p[:,2])<0.50)&(np.abs(p[:,1])>0.55)&(np.abs(p[:,1])<1.3)
        o=(r>0.9)&(r<12)&~m; G.append(tg[m]);O.append(tg[o]);GI.append(it[m]);OI.append(it[o]);XY.append(np.c_[p[m],it[m],tg[m]]); per.append(m.sum())
G=np.concatenate(G);O=np.concatenate(O);GI=np.concatenate(GI);OI=np.concatenate(OI);XY=np.concatenate(XY)
def h(x): u,n=np.unique(x,return_counts=True); return {int(a):round(float(b)/len(x),3) for a,b in zip(u,n)}
print('candidate box pts',len(G),'tags',h(G)); print('other pts',len(O),'tags',h(O)); print('intensity median box/other',np.median(GI),np.median(OI))
# isolate the thin line: histogram of |z| with fine bins in the box
zz=XY[:,2]; hz,e=np.histogram(zz,bins=np.arange(0.25,0.501,0.01)); print('z (lidar frame, +z down) histogram 0.25..0.50 step 0.01',hz.tolist())
pk=e[np.argmax(hz)]; L=np.abs(zz-(pk+0.005))<0.03; print('peak z',round(pk+0.005,3),'pts in +-3cm',L.sum(),'tags',h(XY[L,4]),'intensity 10/50/90',np.percentile(XY[L,3],[10,50,90]))
yy=np.abs(XY[L,1]); print('|y| hist .55..1.3 step .05',np.histogram(yy,bins=np.arange(0.55,1.301,0.05))[0].tolist()); print('x hist -2..2 step .25',np.histogram(XY[L,0],bins=np.arange(-2,2.01,0.25))[0].tolist())
np.save('ghost.npy',XY[L])
