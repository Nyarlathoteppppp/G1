from PIL import Image
D="/tmp/claude-0/s/952302915169/scratchpad/show/hi/"
w=Image.open(D+"w/440_color.png").convert("RGB"); f=Image.open(D+"f/440_color.png").convert("RGB"); c=Image.open(D+"c/440_color.png").convert("RGB"); p=Image.open(D+"c/440_photo.png").convert("RGB")
def strip(box,scale,name):
    ims=[i.crop(box).resize((int((box[2]-box[0])*scale),int((box[3]-box[1])*scale)),Image.LANCZOS) for i in (w,f,c,p)]
    W=sum(i.width for i in ims)+30; o=Image.new("RGB",(W,ims[0].height),(255,255,255)); x=0
    for i in ims: o.paste(i,(x,0)); x+=i.width+10
    o.save(name); print(name,o.size)
strip((0,280,1152,640),0.45,"whole4.png")
