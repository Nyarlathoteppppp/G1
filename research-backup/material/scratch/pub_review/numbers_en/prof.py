from PIL import Image
import numpy as np
a=np.asarray(Image.open("calibration.en.png").convert("RGB")).astype(float)
# darkness of the number against the orange body: red channel
for name,x0 in (("left",300),("right",1130)):
    for y in (158,162,166,236,242):
        r=a[y-1:y+2, x0:x0+160].mean(0)[:,0]
        r=np.convolve(r,np.ones(3)/3,'same')[2:-2]
        base=np.percentile(r,85); dark=r<base-45
        runs=[];s=None
        for i,d in enumerate(np.r_[dark,False]):
            if d and s is None: s=i
            if not d and s is not None: runs.append((x0+2+s,x0+2+i-1)); s=None
        print(name,"row",y,"dark strokes",runs,"min",int(r.min()),"base",int(base))
