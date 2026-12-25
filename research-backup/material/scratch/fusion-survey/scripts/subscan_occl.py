"""(a) sub-scan rate vs points and latency, (b) parallax occlusion band, (c) lost delta-v from 4 g clipping estimate (public G1 data)"""
import numpy as np
D='/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'
for n in ('spin.bag','run.bag'):
    I=np.load(D+n+'.npz')['I'];t=I[:,0];a=I[:,5:8]
    # clipped runs: linearly extrapolate peak from the two unclipped neighbours on each side as a rough lower-bound style estimate
    dv=[]
    for ax in range(3):
        c=np.abs(a[:,ax])>3.99;k=np.flatnonzero(c)
        if len(k)==0: continue
        for e in np.split(k,np.flatnonzero(np.diff(k)>1)+1):
            i,j=e[0],e[-1]
            if i<2 or j>len(t)-3: continue
            s=np.sign(a[i,ax]);l=s*a[i-1,ax];r=s*a[j+1,ax];gl=max(0,l-s*a[i-2,ax]);gr=max(0,r-s*a[j+2,ax]);w=j-i+1
            pk=min(l+gl*(w+1)/2,12) if gl>0 else 4;pk2=min(r+gr*(w+1)/2,12) if gr>0 else 4;p=max(4,(pk+pk2)/2);dv.append(max(0,(p-4))*9.81*0.005*w*0.5)
    dv=np.array(dv);print(n,'clip events',len(dv),'est lost dv m/s med %.3f p90 %.3f max %.3f'%tuple(np.percentile(dv,[50,90,100])))
f=615;b=0.066
for z1,z2 in((0.5,2),(1,3),(2,5),(3,6)): print('foreground %.1f m background %.1f m -> band %.1f px'%(z1,z2,f*b*(1/z1-1/z2)))
for r in (10,20,50): print(r,'Hz -> pts/sub-scan',200000//r,' oldest-point age at arrival ms',1000/r+2)
