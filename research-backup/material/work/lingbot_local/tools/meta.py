import torch, json
s=torch.load("/home/user/work/lingbot_local/weights/local_planner/checkpoint.pt",map_location="cpu",weights_only=True)
def short(x,d=0):
    if isinstance(x,dict): return {k:short(v,d+1) for k,v in x.items()}
    if torch.is_tensor(x): return f"T{tuple(x.shape)}{x.dtype}"
    if isinstance(x,(list,tuple)) and len(x)>12: return f"list{len(x)}:{x[:3]}"
    return x
s["head"]=f'{len(s["head"])} tensors'
print(json.dumps(short(s),default=str,indent=1))
