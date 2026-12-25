import numpy as np
from scipy.spatial import cKDTree
O='/tmp/claude-0/s/952302915169/scratchpad/'
z={k:np.load(O+f'lr_{k}.npz') for k in 'abc'}
X={k:z[k]['xyz'].astype(np.float32) for k in z}
H={k:z[k]['hits'] for k in z}
T={k:cKDTree(X[k]) for k in z}
rng=np.random.default_rng(0)
print('hits distribution',{k:np.percentile(H[k],[5,25,50,75,95]).tolist() for k in H})
for a in 'abc':
    i=rng.choice(len(X[a]),120000,replace=False)
    row=[]
    for b in 'abc':
        if a==b: 
            d=T[b].query(X[a][i],k=2,workers=2)[0][:,1]
        else: d=T[b].query(X[a][i],workers=2)[0]
        row.append((b,[round(float(np.mean(d>t)),4) for t in (0.05,0.0707,0.10,0.15)]))
    print(a,'points farther than 5/7/10/15 cm from',row)
    # only solid points
    j=i[H[a][i]>=8]
    row=[]
    for b in 'abc':
        if a==b: continue
        d=T[b].query(X[a][j],workers=2)[0]
        row.append((b,[round(float(np.mean(d>t)),4) for t in (0.05,0.0707,0.10,0.15)]))
    print('   with >=8 hits',len(j)/len(i),row)
