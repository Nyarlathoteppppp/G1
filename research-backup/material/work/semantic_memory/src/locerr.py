import json,re,numpy as np
from realtime.semantic_memory.memory import SpatialMemory
from scipy.spatial.transform import Rotation as R
W='/home/user/work/semantic_memory/out/'; v=np.load(W+'views.npz'); cor=[c for _,c in sorted(np.load(W+'corrections.npz').items())]
def pose(n):
    T,k=v['T_map_flu'][n].copy(),int(v['keyframe'][n])
    for c in cor[int(v['events'][n]):]: T=c[min(k,len(c)-1)]@T
    return T
Tm=SpatialMemory.load(W+'memory_g1rt.npz').model_input().T_map_memory
print('T_map_memory',Tm.round(3).tolist())
for l in open(W+'probe.jsonl'):
    r=json.loads(l)
    if r['kind']!='localize': continue
    x=[float(s) for s in re.findall(r'[+-]\d+\.\d+',r['text'])]; P=np.eye(4); P[:3,3]=x[:3]; P[:3,:3]=R.from_quat(x[3:]).as_matrix(); P=Tm@P; T=pose(r['view']); d=np.linalg.inv(T)@P
    old=np.linalg.inv(v['T_map_flu'][r['view']])@P
    print(r['view'],'d_cam fwd/left/up',d[:3,3].round(2),'rotvec deg',np.degrees(R.from_matrix(d[:3,:3]).as_rotvec()).round(1),'| with insertion pose',old[:3,3].round(2),'| true pitch/roll',R.from_matrix(T[:3,:3]).as_euler('ZYX',degrees=True)[1:].round(1))
