from PIL import Image, ImageDraw
import numpy as np
D='/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front'
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
m=np.load(W+'map.npy')
photo={int(r[0]):int(r[4]) for r in m}
reg=[(30,(0,40,60,110)),(34,(110,60,160,100)),(35,(110,50,170,100)),(36,(80,40,150,100)),(37,(40,30,110,110)),(38,(0,0,50,120)),(74,(90,40,150,120)),(75,(170,20,240,130)),(68,(0,50,60,100)),(10,(0,50,60,100)),(30,(230,30,276,140)),(67,(240,40,276,110)),(66,(240,40,276,110))]
tiles=[]
for f,b in reg:
    o=Image.open(f'{D}/{photo[f]:06d}.jpeg').convert('RGB'); s=o.width/276
    x0,y0,x1,y1=b; c=o.crop((int(x0*s),int((y0+14)*s),int(x1*s),int((y1+14)*s)))
    a=Image.open(f'{W}map-growth/{f:03d}.png').convert('RGB').crop((906+x0,386+y0,906+x1,386+y1))
    h=430
    c=c.resize((int(c.width*h/c.height),h),Image.LANCZOS); a=a.resize((int(a.width*h/a.height),h),Image.BICUBIC)
    t=Image.new('RGB',(c.width+a.width+14,h+20),(255,255,255)); t.paste(c,(0,20)); t.paste(a,(c.width+6,20)); ImageDraw.Draw(t).text((3,4),f'frame {f} photo {photo[f]}: original | published',fill=(200,0,0)); tiles.append(t)
def sheet(ts,out,maxw=2000):
    rows=[];row=[];w=0
    for t in ts:
        if w+t.width>maxw and row: rows.append(row);row=[];w=0
        row.append(t); w+=t.width
    rows.append(row)
    W_=max(sum(t.width for t in r) for r in rows); H=sum(max(t.height for t in r) for r in rows)
    s=Image.new('RGB',(W_,H),(255,255,255)); y=0
    for r in rows:
        x=0
        for t in r: s.paste(t,(x,y)); x+=t.width
        y+=max(t.height for t in r)
    s.save(out); print(out,s.size)
sheet(tiles[:7],W+'crop_d.png'); sheet(tiles[7:],W+'crop_e.png')
