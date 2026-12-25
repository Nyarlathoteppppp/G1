import torch,numpy as np,sys
torch.set_num_threads(1)
from realtime.vision.export_onnx import load_official,FixedVision,FixedHead
from realtime.vision.lingbot_local import patches, token_metadata, route_window
W="/home/user/work/lingbot_local/weights"; S="/home/user/robbyant/lingbot-navi"
m,_,rc,_=load_official(W,S)
w,h=320,256
im=np.random.default_rng(0).integers(0,255,(8,10,3),np.uint8); import cv2; im=cv2.resize(im,(w,h),interpolation=cv2.INTER_CUBIC)
x=torch.from_numpy(patches(im)); g=torch.tensor([[1,h//16,w//16]])
rel=lambda a,b: float((a.float()-b.float()).norm()/b.float().norm())
R=route_window(np.array([[0,0,0],[2,0.1,0],[4,1.,0]]),np.zeros(3),np.eye(3))[0]; R=torch.from_numpy(R)[None]
meta=torch.from_numpy(token_metadata(h,w,0.,[0,1,1]))[None]; pad=torch.zeros(1,w*h//1024,dtype=torch.bool)
fh=FixedHead(m.head)
with torch.no_grad():
    out={}
    for p in ("bf16","fp32"):
        if p=="fp32": m.vision.float()
        d=torch.bfloat16 if p=="bf16" else torch.float32
        o=m.vision(x.to(d),grid_thw=g).pooler_output
        o1=m.vision(x.to(d),grid_thw=g).pooler_output
        o2=m.vision(torch.cat([x,x.flip(0)]).to(d),grid_thw=torch.cat([g,g])).pooler_output[:len(o)]
        fv=FixedVision(m.vision,w,h,convolution=p=="bf16").eval(); a=fv(x.to(d))
        e=fv.embed(x.to(d)); e0=m.vision.patch_embed(x.to(d))
        print(p,"repeat",rel(o1,o),"official 2-image batch vs 1",rel(o2,o),"fixed vs official",rel(a,o),"embed",rel(e,e0))
        out[p]=o.float(); out[p+"f"]=a.float()
        for n,f in (("official",o),("batch2",o2),("fixed",a)):
            q=m.head(R,visual_tokens=f.float()[None],visual_metadata=meta,visual_padding_mask=pad); q2=fh(R,f.float()[None],meta,pad)
            if n=="official": ref=q["xyz"]
            print("   ",n,"waypoint diff mm to official %.4f"%(1e3*(q["xyz"]-ref).abs().max()),"FixedHead vs head mm %.5f"%(1e3*(q2[0]-q["xyz"]).abs().max()), float((q2[1]-q["action_logits"]).abs().max()))
    print("official bf16 vs official fp32",rel(out["bf16"],out["fp32"]))
