import sys, os
from PIL import Image
d='/home/user/wt/main/docs/images/realtime/'
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
for name in ['map-growth','closed-loop']:
    o=W+name; os.makedirs(o, exist_ok=True)
    im=Image.open(d+name+'.webp')
    for i in range(im.n_frames):
        im.seek(i); im.convert('RGB').save(f'{o}/{i:03d}.png', compress_level=1)
    print(name, im.n_frames)
for n in ['map-growth-still','closed-loop-still','fusion.zh','fusion.en','calibration.zh','calibration.en']:
    im=Image.open(d+n+'.webp'); 
    if im.mode=='RGBA':
        a=im.getchannel('A'); print(n,'alpha',a.getextrema())
    im.convert('RGBA').save(f'{W}{n}.png', compress_level=1)
