import sys
from PIL import Image
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
for n,h in (('page_zh_1012_light',1400),('page_en_1012_dark',1400)):
    im=Image.open(W+n+'.png'); print(n,im.size)
    for k,y in enumerate(range(0,im.height,h)): im.crop((0,y,im.width,min(y+h,im.height))).save(f'{W}{n}_{k}.png')
for n in ('page_zh_390_light','page_en_390_dark'):
    im=Image.open(W+n+'.png'); print(n,im.size)
    # phone pages: strips side by side, 2x
    H=1800; k=0; strips=[im.crop((0,y,im.width,min(y+H,im.height))) for y in range(0,im.height,H)]
    for a in range(0,len(strips),3):
        g=strips[a:a+3]; s=Image.new('RGB',(sum(i.width for i in g)+20*(len(g)-1),H),(128,128,128)); x=0
        for i in g: s.paste(i,(x,0)); x+=i.width+20
        s.save(f'{W}{n}_{k}.png'); k+=1
    print(k)
