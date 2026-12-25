"""Projects hand-marked map boxes into views; writes truth.json."""
import json,numpy as np,cv2,itertools
W='/home/user/work/semantic_memory/out/'; v=np.load(W+'views.npz')
T=eval(open('/home/user/work/semantic_memory/src/truth.txt').read())
json.dump({k:[b for b,_ in x] for k,x in T.items()},open(W+'truth.json','w'))
ims=[]
for k,x in T.items():
    for b,n in x:
        im=cv2.imread(W+f'views/{n:04d}.png'); M=np.linalg.inv(v['T_map_flu'][n]); P=np.array(list(itertools.product(b[:2],b[2:4],b[4:])),float); p=P@M[:3,:3].T+M[:3,3]
        c=lambda q:(int(319.5-320*q[1]/q[0]),int(239.5-320*q[2]/q[0]))
        for i,j in itertools.combinations(range(8),2):
            if bin(i^j).count('1')==1:
                s=[p[i]+(p[j]-p[i])*a for a in np.linspace(0,1,30)]; s=[c(q) for q in s if q[0]>.2]
                for a,d in zip(s[:-1],s[1:]): cv2.line(im,a,d,(0,255,255),2)
        cv2.putText(im,f'{n} {k[:40]}',(5,20),0,.6,(0,0,255),2); ims.append(im)
while len(ims)%4: ims.append(np.zeros_like(ims[0]))
cv2.imwrite(W+'truth.jpg',cv2.resize(np.vstack([np.hstack(ims[i:i+4]) for i in range(0,len(ims),4)]),None,fx=.75,fy=.75))
