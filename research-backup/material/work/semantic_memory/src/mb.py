import torch,time
torch.set_num_threads(2); torch.manual_seed(0)
w=torch.randn(9216,2560)*0.02
def q(w):
    s=w.abs().amax(1).clamp_min(1e-9)/127
    return torch.clamp(torch.round(w/s[:,None]),-128,127).to(torch.int8), s
wi,s=q(w); wb=w.bfloat16()
for n in (1,17,71):
    x=(torch.randn(n,2560)).bfloat16()
    ref=x.float()@w.T
    for name,f in dict(bf16=lambda: torch.nn.functional.linear(x,wb), int8=lambda: torch._weight_int8pack_mm(x,wi,s.bfloat16()),
                       int8f=lambda: torch._weight_int8pack_mm(x.float(),wi,s)).items():
        try:
            f(); t=[]
            for _ in range(15):
                a=time.perf_counter(); y=f(); t.append(time.perf_counter()-a)
            print(n,name,round(1e3*sorted(t)[7],2),round(1e3*min(t),2),'ms rel',((y.float()-ref).norm()/ref.norm()).item())
        except Exception as e: print(n,name,e)
