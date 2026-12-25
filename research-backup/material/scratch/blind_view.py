import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.config.g1 import core_config
O='/tmp/claude-0/s/952302915169/scratchpad'
f,ts=sys.argv[1],[float(x) for x in sys.argv[2].split(',')]
d=np.load(f'{O}/trk/{f}.npz'); off=np.concatenate([[0],np.cumsum(d['n'])]); c=core_config().local_map
L=_core.LocalMap(c); first=True; ms=[];k=0
for i,t in enumerate(d['t']):
    xyz=d['xyz'][off[i]:off[i+1]]; foot=d['foot'][i]; o=d['origin'][i]
    if first: L.assume_free(foot[0],foot[1],1.0,foot[2]); first=False
    st=L.update(t,xyz,o,foot); ms.append((st.ms_esdf,st.ms_total)); k+=len(L.blind_edges)
    if any(abs(t-q)<0.05 for q in ts):
        S=np.asarray(L.state); g=np.array(L.grid_origin); b=np.asarray(L.blind_edges)
        img=np.zeros((*S.shape,3),np.uint8); img[S==0]=(70,70,70); img[S==1]=(220,220,220); img[S==2]=(30,30,160); img[S==3]=(200,0,200)
        ij=((b-g)/c.cell).astype(int); img[ij[:,1],ij[:,0]]=(0,90,255) if False else (255,120,0)
        for w in d['walk'][i]:
            q=((w[:2]-g)/c.cell).astype(int)
            if (q>3).all() and (q<250).all(): img[q[1]-2:q[1]+3,q[0]-2:q[0]+3]=(0,170,0)
        q=((o[:2]-g)/c.cell).astype(int); img[q[1]-2:q[1]+3,q[0]-2:q[0]+3]=(220,0,0)
        from PIL import Image
        a=70; Image.fromarray(img[q[1]-a:q[1]+a,q[0]-a:q[0]+a][::-1]).resize((560,560),0).save(f'{O}/blind_{f}_{t:.0f}.png'); print(t,len(b),'dist',np.sort(np.linalg.norm(b-o[:2],axis=1))[:3])
print('ms esdf+blind',np.mean(ms,0),'edges/scan',k/len(d['t']))
