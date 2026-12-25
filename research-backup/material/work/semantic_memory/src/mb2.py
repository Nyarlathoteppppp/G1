import torch,time
torch.set_num_threads(2)
F=torch.nn.functional
def T(f,n=5):
    f(); r=[]
    for _ in range(n): a=time.perf_counter(); f(); r.append(time.perf_counter()-a)
    return round(1e3*min(r),1),round(1e3*sorted(r)[len(r)//2],1)
q=torch.randn(1,16,1200,64)
for d in (torch.bfloat16,torch.float32):
    x=q.to(d); print('sdpa',d,T(lambda:F.scaled_dot_product_attention(x,x,x)))
w=torch.randn(4096,1024)
for d in (torch.bfloat16,torch.float32):
    y=torch.randn(1200,1024).to(d); ww=w.to(d); print('lin',d,T(lambda:F.linear(y,ww)))
z=torch.randn(1200,4096)
for d in (torch.bfloat16,torch.float32): zz=z.to(d); print('gelu tanh',d,T(lambda:F.gelu(zz,approximate='tanh')))
