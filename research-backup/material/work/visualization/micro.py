import numpy as np,time
from realtime import _core
c=_core.ColorMap()
rng=np.random.default_rng(0)
for k in range(60):
    p=np.column_stack([rng.uniform(-40,40,200000),rng.uniform(-40,40,200000),rng.integers(0,3,200000)*2.7+rng.normal(0,.01,200000)]).astype(np.float32)
    c.insert(p,0,k)
print(len(c),c.blocks,len(c)/c.blocks)
def T(f,n=30):
    a=[]
    for _ in range(n):
        t=time.perf_counter();f();a.append((time.perf_counter()-t)*1e3)
    return np.percentile(a,[50,95]).round(3)
print('changed0',T(lambda:c.changed_blocks(0)),'changed none',T(lambda:c.changed_blocks(c.version)))
k=c.changed_blocks(0)
print('extract 100',T(lambda:[c.extract_block(int(x),2) for x in k[:100]]))
print('extract all',T(lambda:c.extract(0,2),5))
