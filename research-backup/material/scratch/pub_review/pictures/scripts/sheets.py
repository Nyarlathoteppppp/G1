import sys
from PIL import Image, ImageDraw
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
name, cols, scale, lo, hi, out = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), sys.argv[6]
box = tuple(int(v) for v in sys.argv[7].split(',')) if len(sys.argv)>7 else None
t=[]
for i in range(lo,hi):
    im=Image.open(f'{W}{name}/{i:03d}.png').convert('RGB')
    if box: im=im.crop(box)
    im=im.resize((round(im.width*scale), round(im.height*scale)), Image.LANCZOS)
    c=Image.new('RGB',(im.width+4, im.height+20),(255,255,255)); c.paste(im,(0,20)); ImageDraw.Draw(c).text((3,4),f'frame {i}',fill=(200,0,0)); t.append(c)
w,h=t[0].size; rows=(len(t)+cols-1)//cols
s=Image.new('RGB',(w*cols,h*rows),(255,255,255))
for k,c in enumerate(t): s.paste(c,(k%cols*w,k//cols*h))
s.save(out); print(s.size)
