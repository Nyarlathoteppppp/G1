"""Why is every localisation about 0.8 m behind the camera? Controls and image-format variants. BF16."""
import json,os,sys,cv2,numpy as np,torch
torch.set_num_threads(2)
from realtime.vision.lingbot_global import LingBotGlobal
from realtime.semantic_memory.memory import ModelInput
W='/home/user/work/semantic_memory/out/'; S='/home/user/robbyant/lingbot-navi/examples/sample_data/'
v=np.load(W+'views.npz'); cor=[c for _,c in sorted(np.load(W+'corrections.npz').items())]
def pose(n):
    T,k=v['T_map_flu'][n].copy(),int(v['keyframe'][n])
    for c in cor[int(v['events'][n]):]: T=c[min(k,len(c)-1)]@T
    return T
def err(P,T):
    d=np.linalg.inv(T)@P; return dict(fwd_left_up=d[:3,3].round(2).tolist(),m=round(float(np.linalg.norm(d[:3,3])),2),deg=round(float(np.degrees(np.arccos(np.clip((np.trace(d[:3,:3])-1)/2,-1,1)))),1))
def out(**k): print(json.dumps(k),flush=True); open(W+'probe2.jsonl','a').write(json.dumps(k)+'\n')
g=LingBotGlobal('/home/user/work/semantic_memory/ckpt','/home/user/robbyant/lingbot-navi',int8=os.environ.get('I8')=='1'); 
d=np.load(S+'memory.npz'); N=len(d['memory_xyz']); m=ModelInput(d['memory_xyz'].copy(),d['memory_features'].astype(np.float32),d['block_cu_seqlens'].copy(),np.eye(4),np.arange(N),1,0.0)

if len(sys.argv)>1: print('encode',N,round(g.encode(m),1)); g.save_encoded(W+'encoded_sample.pt'); sys.exit()
g.load_encoded(W+'encoded_sample.pt'); s=0.0; sc=json.load(open(S+'scene.json'))['views'][0]; T=np.array(sc['camera_to_first_block_flu']); pub=json.load(open(S+'demo5_route.json'))['predicted_poses'][0]
from realtime.geometry import quat_to_matrix
P=np.eye(4); P[:3,:3],P[:3,3]=quat_to_matrix(pub[3:]),pub[:3]
a=g.localize(cv2.imread(S+'query.png'),0.0); out(view='official sample',encode_s=round(s,1),points=N,ours_vs_truth=err(a.pose,T),published_vs_truth=err(P,T),ours_vs_published=err(a.pose,P),pose=a.pose[:3,3].round(3).tolist(),s=a.timing['decode_s'])
g.load_encoded(W+'encoded.pt')
def zoom(im,h0,h1):
    s=np.tan(np.radians(h1/2))/np.tan(np.radians(h0/2)); w,h=640*s,480*s; M=np.float32([[1/s,0,(640-w)/2*-1/s],[0,1/s,(480-h)/2*-1/s]]); return cv2.warpAffine(im,M,(640,480),flags=cv2.INTER_CUBIC)
for n in (243,157):
    im=cv2.imread(W+f'views/{n:04d}.png'); T=pose(n)
    for name,q in (('640x352',im[64:416]),('hfov70',zoom(im,90,70))):
        a=g.localize(q,0.0); out(view=n,variant=name,finish=a.finish_reason,**(err(a.pose,T) if a.pose is not None else {}))
n=156; a=g.localize(cv2.imread(W+f'views/{n:04d}.png'),0.0); out(view=n,variant='in the memory',**err(a.pose,pose(n)))
