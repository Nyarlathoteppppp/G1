"""Localisation, route and frontier on views that are not in the memory. BF16."""
import json,os,time,cv2,numpy as np,torch
torch.set_num_threads(2)
from realtime.vision.lingbot_global import LingBotGlobal
from realtime.benchmarks.semantic_grandtour import coarse_first
W='/home/user/work/semantic_memory/out/'
v=np.load(W+'views.npz'); used=set(coarse_first(len(v['t']))[:180]); cor=[c for _,c in sorted(np.load(W+'corrections.npz').items())]
def pose(n):
    T,k=v['T_map_flu'][n].copy(),int(v['keyframe'][n])
    for c in cor[int(v['events'][n]):]: T=c[min(k,len(c)-1)]@T
    return T
g=LingBotGlobal('/home/user/work/semantic_memory/ckpt','/home/user/robbyant/lingbot-navi'); g.load_encoded(W+'encoded.pt')
held=[n for n in range(len(v['t'])) if n not in used]; pick=[held[i] for i in np.linspace(4,len(held)-5,8).astype(int)]
g_grid=np.load(W+'map.npz'); st,o,c=g_grid['state'],g_grid['origin'],float(g_grid['cell'])
def out(**k):
    print(json.dumps(k),flush=True); open(W+'probe.jsonl','a').write(json.dumps(k)+'\n')
for n in pick:
    T=pose(n); a=g.localize(cv2.imread(W+f'views/{n:04d}.png'),float(v['t'][n])); r=dict(kind='localize',view=n,nearest_used=min(abs(n-u) for u in used),text=a.text[:160],finish=a.finish_reason,s=round(a.timing['decode_s'],1),load=round(os.getloadavg()[0],1))
    if a.pose is not None:
        d=np.linalg.inv(T)@a.pose; r|=dict(err_m=round(float(np.linalg.norm(d[:3,3])),2),err_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(d[:3,:3])-1)/2,-1,1)))),1))
    out(**r)
goals={'black Range Rover':(8.103,-2.432,-.258),'yellow tripod':(3.807,-12.026,-.023),'spoked wheel':(5.279,-24.866,.184)}
for (name,goal),n in zip(goals.items(),(pick[5],pick[3],pick[1])):
    T=pose(n); a=g.route(cv2.imread(W+f'views/{n:04d}.png'),float(v['t'][n]),T,np.array(goal)); r=dict(kind='route',goal=name,view=n,finish=a.finish_reason,s=round(a.timing['decode_s'],1),load=round(os.getloadavg()[0],1),text=a.text[:160])
    if a.path is not None:
        p=a.path; i=np.floor((p[:,:2]-o)/c).astype(int); ok=((i>=0)&(i<st.shape)).all(1); s=np.full(len(p),-1); s[ok]=st[i[ok,0],i[ok,1]]
        r|=dict(start_err=round(float(np.linalg.norm(p[0,:2]-T[:2,3])),2),end_to_goal=round(float(np.linalg.norm(p[-1,:2]-np.array(goal)[:2])),2),length=round(float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum()),1),straight=round(float(np.linalg.norm(T[:2,3]-np.array(goal)[:2])),1),states={int(a):int(b) for a,b in zip(*np.unique(s,return_counts=True))},path=p[::8].round(2).tolist())
    out(**r)
a=g.frontier('refrigerator',pose(pick[3])[:3,3]); out(kind='frontier',text=a.text[:200],finish=a.finish_reason,centers=a.centers.round(2).tolist(),frm=pose(pick[3])[:3,3].round(2).tolist())
