import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, cv2, argparse
from pathlib import Path
from types import SimpleNamespace
from realtime.benchmarks import semantic_objects as so
from realtime.semantic_memory.depth import PatchDepth
from realtime.semantic_memory.objects import places_in_map
from realtime.vision.open_vocabulary import Detections
from realtime.geometry import transform
W=Path('/home/user/work/semantic_memory/out')
m,texts,_=so.build(SimpleNamespace(work=str(W),stride=1))
v,c,o=np.load(W/'views.npz'),np.load(W/'corrections.npz'),np.load(W/'owlv2.npz')
print(v.files)
imgs=v['image'] if 'image' in v.files else None
T_true=None
rows=[]
C=[c[k] for k in sorted(c.files)]
for q in sys.argv[1:]:
    t=texts[q]
    for b in m.query(t,min_views=2,limit=3):
        best=(0,None,None)
        for i in range(len(v['t'])):
            if f'v{i}' not in o.files: continue
            f=Detections.unpack(o[f'v{i}']); 
            if not len(f.boxes): continue
            d=PatchDepth(v['depth'][i],v['points'][i],np.zeros((15,20)),v['spread'][i],v['valid'][i])
            s=f.scores(t[None] if t.ndim==1 else t)[:,0]
            for j,p in enumerate(places_in_map(f,d,32,cfg=m.cfg)):
                if p is None: continue
                x=p.center
                k=int(v['keyframe'][i])
                for e in range(int(v['events'][i]),len(C)): x=transform(C[e][min(k,len(C[e])-1)],x[None])[0]
                if np.linalg.norm(x-b.position)<0.8 and s[j]>best[0]: best=(s[j],i,f.boxes[j])
        rows.append((q,b,best)); print(q,np.round(b.position,2),round(b.score,3),'best view',best[1],round(float(best[0]),3))
import pickle; pickle.dump([(q,b.position,b.score,i[1],i[2]) for q,b,i in rows],open('/tmp/claude-0/s/952302915169/scratchpad/crops.pkl','wb'))
