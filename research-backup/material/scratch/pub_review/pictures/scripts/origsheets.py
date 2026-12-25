from PIL import Image, ImageDraw
import numpy as np
D='/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front'
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
m=np.load(W+'map.npy'); seen={}
for r in m: seen.setdefault(int(r[4]),[]).append(int(r[0]))
ks=sorted(seen); print(len(ks))
S=1920/276
for part in range(0,len(ks),9):
    s=Image.new('RGB',(3*660,3*390),(255,255,255))
    for j,k in enumerate(ks[part:part+9]):
        o=Image.open(f'{D}/{k:06d}.jpeg').convert('RGB'); o=o.crop((0,int(14*S),1920,int(170*S))).resize((656,371),Image.LANCZOS)
        s.paste(o,(j%3*660,j//3*390+17)); ImageDraw.Draw(s).text((j%3*660+3,j//3*390+2),f'photo {k}, frames {seen[k]}',fill=(200,0,0))
    s.save(f'{W}orig_{part//9}.png')
