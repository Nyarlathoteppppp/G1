from PIL import Image
W='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
# zoom: number and wheel in calibration left/right and in photo
c=Image.open(W+'calibration.en.png').convert('RGB')
f=Image.open(W+'fusion.en.png').convert('RGB')
a=c.crop((300,130,460,260)); b=c.crop((1130,130,1290,260)); p=f.crop((150,130,230,195)); q=f.crop((890,280,1050,430))
def up(im,h): return im.resize((int(im.width*h/im.height),h),Image.LANCZOS)
ims=[up(p,500),up(q,500),up(a,500),up(b,500)]
s=Image.new('RGB',(sum(i.width for i in ims)+30,500),(255,255,255)); x=0
for i in ims: s.paste(i,(x,0)); x+=i.width+10
s.save(W+'zoom_six.png'); print(s.size)
a=c.crop((580,60,840,320)); b=c.crop((1420,60,1680,320)); p=f.crop((300,100,420,235)); q=f.crop((1170,200,1420,480))
ims=[up(p,480),up(q,480),up(a,480),up(b,480)]
s=Image.new('RGB',(sum(i.width for i in ims)+30,480),(255,255,255)); x=0
for i in ims: s.paste(i,(x,0)); x+=i.width+10
s.save(W+'zoom_wheel.png'); print(s.size)
# edges on white and dark
for n in ('fusion.en','calibration.en'):
    r=Image.open(W+n+'.png')
    for name,bg in (('light',(255,255,255)),('dark',(13,17,23))):
        k=Image.new('RGBA',r.size,bg+(255,)); k.alpha_composite(r); k=k.convert('RGB'); k.save(f'{W}{n}.{name}.full.png')
        k.resize((1012,round(1012*r.height/r.width)),Image.LANCZOS).save(f'{W}{n}.{name}.1012.png')
        k.resize((358,round(358*r.height/r.width)),Image.LANCZOS).save(f'{W}{n}.{name}.358.png')
a=Image.open(W+'fusion.en.light.full.png').crop((530,250,600,320)).resize((560,560),Image.NEAREST); b=Image.open(W+'fusion.en.dark.full.png').crop((530,250,600,320)).resize((560,560),Image.NEAREST)
c1=Image.open(W+'calibration.en.light.full.png').crop((810,280,880,340)).resize((653,560),Image.NEAREST); d=Image.open(W+'calibration.en.dark.full.png').crop((810,280,880,340)).resize((653,560),Image.NEAREST)
s=Image.new('RGB',(560*2+653*2+30,560),(200,0,200)); x=0
for i in (a,b,c1,d): s.paste(i,(x,0)); x+=i.width+10
s.save(W+'zoom_edges.png'); print(s.size)
