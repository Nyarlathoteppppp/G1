import numpy as np, sys
from PIL import Image
g=np.load('/tmp/claude-0/s/952302915169/scratchpad/show/grow3.npz')
image, n, t, pt, way = g['image'], g['n'], g['t'], g['pt'], g['way']
index=image[n]
D='/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front'
people={23,25,27,29,31,51,53,55,57,63,65,95,105,111,113,115,121,159,161,163}
print('shots',len(t),'poses',len(pt),'voxel',g['voxel'])
order=[i for i in list(range(1,len(t),2))+([len(t)-1] if (len(t)-2)%2 else []) if i<=153]
print(len(order), order[-1])
held=None; rows=[]
for f,i in enumerate(order, start=1):
    k=min(int(index[i])-1,3407)
    if i not in people or held is None: held=k
    rows.append((f,i,round(float(t[i]-pt[0]),1),k,held))
for r in rows: print('frame %d idx %d t %.1f current photo %d shown photo %d %s'%(*r,'HELD' if r[3]!=r[4] else ''))
np.save('/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/map.npy',np.array([(r[0],r[1],r[2],r[3],r[4]) for r in rows]))
w=way.astype(float)
step=np.linalg.norm(np.diff(w,axis=0),axis=1)
print('sum of raw steps', step.sum(), 'end time', pt[-1]-pt[0], 'poses', len(w))
walked,last,length=[0.0],w[0],0.0
for a in w[1:]:
    d=np.linalg.norm(a-last)
    if d>=0.2: length+=d; last=a
    walked.append(length)
print('walked in 0.2 m steps: at 153', walked[int(n[153])], 'at the end', walked[-1])
