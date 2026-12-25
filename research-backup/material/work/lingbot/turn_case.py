# 纯数值检查：模型输出“先原地转、再前进”时 reanchor 怎么处理。合成输入，不涉及模型。
import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.navigation.reanchor import StampedPath, reanchor
def slots(turns, step=0.25, n=10, deg=15):
    p=np.zeros(3); yaw=0; out=[]
    for k in range(n):
        if k<turns: yaw+=np.radians(deg)
        else: p=p+step*np.array([np.cos(yaw),np.sin(yaw),0])
        out.append(p.copy())
    return np.array(out)
far=lambda q: np.full(len(q),9.0)
for t in (0,4,6,7,8,9,10):
    s=StampedPath(0.0, slots(t), np.eye(4))
    r=reanchor(s,0.7,np.zeros(2),0,far)
    print(t,'turns', r.reason, round(r.weight,3), None if r.path is None else round(float(np.linalg.norm(np.diff(r.path,axis=0),axis=1).sum()),2))
for age in (0.2,0.35,0.7,1.1,1.44,1.7):
    s=StampedPath(0.0, slots(0), np.eye(4))
    r=reanchor(s,age,np.array([0.5*age,0]),0,far); print(age,r.reason,round(r.weight,3),None if r.path is None else round(float(np.linalg.norm(np.diff(r.path,axis=0),axis=1).sum()),2))
