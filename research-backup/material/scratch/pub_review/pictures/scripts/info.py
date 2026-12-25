import sys, os
from PIL import Image
d='/home/user/wt/main/docs/images/realtime/'
for f in sorted(os.listdir(d)):
    if not f.endswith('.webp'): continue
    im=Image.open(d+f)
    n=getattr(im,'n_frames',1)
    durs=[]
    for i in range(n):
        im.seek(i)
        im.load()
        durs.append(im.info.get('duration'))
    print(f, im.size, im.mode, 'frames',n,'loop',im.info.get('loop'),'total ms', sum(x or 0 for x in durs), 'distinct durs', sorted(set(durs), key=lambda x:(x is None,x)), 'exif' , bool(im.info.get('exif')), 'xmp', bool(im.info.get('xmp')), os.path.getsize(d+f))
    print('   first durs', durs[:5], 'last durs', durs[-5:])
for f in ['office-coverage.png','office-coverage.en.png','office-registration.png','office-viewer.png']:
    im=Image.open('/home/user/wt/main/docs/images/'+f)
    print(f, im.size, im.mode, {k:(v if len(str(v))<200 else '...') for k,v in im.info.items()})
