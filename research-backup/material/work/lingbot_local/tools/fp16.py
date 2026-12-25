import torch,numpy as np
torch.set_num_threads(1)
from realtime.vision.export_onnx import load_modules
from realtime.vision.lingbot_local import *
from realtime.benchmarks.lingbot_local import Scene
W="/home/user/work/lingbot_local/weights"; S="/home/user/robbyant/lingbot-navi"
s=Scene("/home/user/data/grandtour/2024-11-11-16-14-23","/home/user/work/lingbot_local/scene.npz","hdr_front"); c=LingBotLocalConfig(); K=view_intrinsics(c)
ims=[]
for i in (650,1500,2600):
    R=s.poses[i][:3,:3]; ims.append(patches(virtual_view(s.image(int(s.index[i])),s.cam,R.T@view_rotation(R,False)@R_FLU_OPTICAL,K,(640,480))[0]))
v,h=load_modules(W,S,(640,480),"fp32")
peak={}
def hook(name):
    def f(m,i,o): peak[name]=max(peak.get(name,0),float(o.detach().float().abs().max()))
    return f
for k,b in enumerate(v.blocks): b.register_forward_hook(lambda m,i,o:None); b.mlp.linear_fc1.register_forward_hook(hook("fc1")); b.mlp.linear_fc2.register_forward_hook(hook("fc2")); b.attn.qkv.register_forward_hook(hook("qkv")); b.norm1.register_forward_hook(lambda m,i,o:peak.__setitem__("residual",max(peak.get("residual",0),float(i[0].float().abs().max()))))
with torch.no_grad():
    a=[v(torch.from_numpy(x)) for x in ims]; print("largest activations",{k:round(q,1) for k,q in peak.items()})
    v.half(); b=[v(torch.from_numpy(x).half()).float() for x in ims]
    print("finite",all(torch.isfinite(x).all() for x in b),"relative rms",[round(float((x-y).norm()/y.norm()),5) for x,y in zip(b,a)])
    m=torch.from_numpy(np.concatenate([token_metadata(480,640,-0.5*(2-k),[k<2,k==1,k==2]) for k in range(3)]))[None]
    r=torch.from_numpy(np.column_stack([np.linspace(-.5,4,16),np.zeros((16,2))]).astype(np.float32))[None]; p=torch.zeros(1,900,dtype=torch.bool)
    q=[h(r,torch.cat(z)[None],m,p) for z in (a,b)]; print("waypoint diff mm",round(1e3*float((q[0][0]-q[1][0]).abs().max()),3))
    print("logits, arrival diff",float((q[0][1]-q[1][1]).abs().max()),float((q[0][2]-q[1][2]).abs().max()))
