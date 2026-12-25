import sys, glob, numpy as np
from PIL import Image
base='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
for name,inset in (('map-growth',(905,382,1188,546)),('closed-loop',None)):
    fs=sorted(glob.glob(base+name+'/*.png'))
    prev=None; rows=[]; stack=[]
    for f in fs:
        a=np.asarray(Image.open(f).convert('RGB')).astype(np.int16)
        stack.append(a[::4,::4].mean(2))
        if prev is not None:
            d=np.abs(a-prev).mean(2)
            m=np.ones(d.shape,bool)
            if inset: x0,y0,x1,y1=inset; m[y0:y1,x0:x1]=False
            m[int(d.shape[0]*0.86):, :int(d.shape[1]*0.55)]=False  # labels
            rows.append((d[m].mean(), (d[m]>25).mean()*100, a.mean(), ))
        prev=a
    r=np.array(rows); print(name,len(fs),'frames; mean abs diff median %.2f p95 %.2f max %.2f at frame %d; changed>25: median %.2f%% max %.2f%% at %d'%(np.median(r[:,0]),np.percentile(r[:,0],95),r[:,0].max(),r[:,0].argmax()+1,np.median(r[:,1]),r[:,1].max(),r[:,1].argmax()+1))
    print('  largest five', [(int(i)+1, round(float(r[i,0]),2), round(float(r[i,1]),2)) for i in np.argsort(-r[:,0])[:6]])
    s=np.stack(stack); # flicker: pixel goes A -> B -> A over three frames
    back=(np.abs(s[2:]-s[:-2])<8)&(np.abs(s[1:-1]-s[:-2])>30)
    print('  there-and-back pixels per frame: median %.3f%% max %.3f%% at %d'%(np.median(back.mean((1,2)))*100, back.mean((1,2)).max()*100, back.mean((1,2)).argmax()+1))
    print('  mean brightness first/last/min/max', [round(float(x),1) for x in (r[0,2],r[-1,2],r[:,2].min(),r[:,2].max())])
