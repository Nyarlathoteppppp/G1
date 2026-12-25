import sys
from PIL import Image, ImageDraw
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
# inset box in the 1200x560 frame: x = 1200-276-18, y = 560-156-18
x,y=1200-276-18,560-156-18
S=2.4; cols=3
for part in range(7):
    t=[]
    for i in range(part*12, min(78,(part+1)*12)):
        im=Image.open(f'{W}map-growth/{i:03d}.png').convert('RGB').crop((x-3,y-3,x+276+3,y+156+3))
        im=im.resize((round(im.width*S), round(im.height*S)), Image.LANCZOS)
        c=Image.new('RGB',(im.width+6, im.height+18),(255,255,255)); c.paste(im,(0,16)); ImageDraw.Draw(c).text((3,2),f'frame {i}',fill=(200,0,0)); t.append(c)
    w,h=t[0].size; rows=(len(t)+cols-1)//cols
    s=Image.new('RGB',(w*cols,h*rows),(255,255,255))
    for k,c in enumerate(t): s.paste(c,(k%cols*w,k//cols*h))
    s.save(f'{W}inset_{part}.png'); print(s.size)
