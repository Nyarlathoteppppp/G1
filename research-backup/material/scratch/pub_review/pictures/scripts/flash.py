import glob, numpy as np
from PIL import Image
base='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
def L(f, box=None, size=None):
    im=Image.open(f).convert('RGB')
    if box: im=im.crop(box)
    if size: im=im.resize(size, Image.BOX)
    c=np.asarray(im).astype(float)/255; c=np.where(c<=0.04045,c/12.92,((c+0.055)/1.055)**2.4)
    return c@np.array([0.2126,0.7152,0.0722])
for name,box in (('map-growth',(905,382,1188,546)),('map-growth',None),('closed-loop',None)):
    fs=sorted(glob.glob(base+name+'/*.png'))
    s=np.stack([L(f,box) for f in fs[1:]])      # first frame is the hold
    n=len(s); best=0; at=0
    scale=(948/1200)**2
    for k in range(0,n-9):
        w=s[k:k+10]; # about one second
        # count direction changes with an amplitude of at least 0.1
        ext=w[0].copy(); dirn=np.zeros(ext.shape,int); trans=np.zeros(ext.shape,int)
        for i in range(1,len(w)):
            d=w[i]-ext; up=d>=0.1; dn=d<=-0.1
            t=(up&(dirn!=1))|(dn&(dirn!=-1)); trans+=t; dirn=np.where(up,1,np.where(dn,-1,dirn)); ext=np.where(up|dn|((dirn==1)&(w[i]>ext))|((dirn==-1)&(w[i]<ext)),w[i],ext)
        a=(trans>=7).sum()*scale   # more than three flashes = more than three pairs of opposing changes
        if a>best: best,at=a,k+1
    print(name,box,'pixels (at 948 px page width) with more than 3 flashes within 1 s: max %.0f at frame %d (limit about 21824 contiguous)'%(best,at), 'inset change per frame mean %.3f'%np.abs(np.diff(s,axis=0)).mean())
