"""Incremental evaluation vs published full evaluation on the real weights: text, image and trajectory segments."""
import os, time, json
import numpy as np, torch, cv2, sys
sys.path.insert(0,"/home/user/robbyant/lingbot-navi")
torch.set_num_threads(int(os.environ.get("T","2")))
from realtime.vision.lingbot_global import LingBotGlobal
from realtime.semantic_memory.memory import SpatialMemory
from lingbot_navi.navigation_transformer.generation import Branch, insert_after
from lingbot_navi.navigation_transformer.prompts import make_messages, encode_prompt
W="/home/user/work/semantic_memory/out/"
g=LingBotGlobal("/home/user/work/semantic_memory/ckpt","/home/user/robbyant/lingbot-navi",int8=os.environ.get("I8")=="1")
m=SpatialMemory.load(W+"memory_g1rt.npz")
keep=np.argsort(np.linalg.norm(m.positions-m.positions[0],axis=1))[:300]; mask=np.ones(len(m),bool); mask[keep]=False; m.remove(mask)
print("encode",round(g.encode(m.model_input()),1),flush=True)
A=g.adapter; sc=g._encoded[1]
from PIL import Image
def branch(task,img):
    kw={}
    if task=="coordinate": kw=dict(goal_xyz=[1.0,2.0,0.0],current_pose=[0,0,0,0,0,0,1.0],localization_answer="The image pose is <|3d_pose|> at (+0.00,+0.00,+0.00), quaternion_xyzw=(+0.0000,+0.0000,+0.0000,+1.0000).")
    p=Image.fromarray(img[...,::-1]) if img is not None else None
    i=encode_prompt(g.model,g.processor,make_messages("a red motorcycle",image=p,task=task,**kw),p,max_context_tokens=A.max_context_tokens)
    return Branch(i["prompt_input_ids"][0],i["prompt_inputs_embeds"][0],i["prompt_position_ids"][:,0],0)
img=cv2.resize(cv2.imread(W+"views/0030.png"),(320,224))
with torch.inference_mode():
    for task in ("grounding","coordinate"):
        im=img if task=="coordinate" else None
        a,b=branch(task,im),branch(task,im)
        sp=dict(_scene_cache=sc)
        t=time.perf_counter(); A._run_branches([a],sp); t1=time.perf_counter()-t
        extra=A.tokenizer.encode("Answer: ",add_special_tokens=False)
        for br in (a,b):
            for tok in extra+[A.token_ids["<|3d_trajectory|>"] if task=="coordinate" else A.token_ids["<|3d_center|>"]]:
                ids=br.ids.new_tensor([tok]); insert_after(br,br.ids.numel()-1,ids,A.embed_token_ids(ids))
                if br is a: t=time.perf_counter(); h=A._run_branches([a],sp)[0][0]; t2=time.perf_counter()-t
            if task=="coordinate":
                pe=A.prompt_embedding; q=(pe.trajectory_queries+pe.trajectory_progress_encoding.to(pe.trajectory_queries)).to(br.embeds)
                insert_after(br,br.ids.numel()-1,br.ids.new_full((78,),-1),q)
                if br is a: h=A._run_branches([a],sp)[0][0]
        t=time.perf_counter(); full=g.published_run_branches([b],sp)[0][0]; t3=time.perf_counter()-t
        n=len(h); e=(h.float()-full[-n:].float()); rel=(e.norm()/full[-n:].float().norm()).item()
        la,lb=A.logits(h[-1]).float(),A.logits(full[-1]).float()
        ca,cb=A._decode_value(h[-1],"center"),A._decode_value(full[-1],"center")
        print(json.dumps(dict(task=task,tokens=int(b.ids.numel()),rel_err=rel,argmax_equal=bool(la.argmax()==lb.argmax()),logit_max_diff=float((la-lb).abs().max()),
              center_diff_m=float((ca-cb).norm()),prefill_s=round(t1,2),one_token_s=round(t2,2),published_full_s=round(t3,2),load=os.getloadavg()[0])),flush=True)
