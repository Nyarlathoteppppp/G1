import sys
from PIL import Image
for p in sys.argv[1:]:
    im=Image.open(p); n=getattr(im,'n_frames',1); d=[]
    for i in range(n):
        im.seek(i); im.load(); d.append(im.info.get('duration'))
    print(p.split('/')[-1], im.size, 'frames',n,'durations',(d[:3],d[-2:]) if n>1 else '', 'total s', sum(x or 0 for x in d)/1000 if n>1 else '')
