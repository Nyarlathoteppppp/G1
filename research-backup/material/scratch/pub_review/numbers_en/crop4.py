from PIL import Image
D="/tmp/claude-0/s/952302915169/scratchpad/show/hi/"
n={"w":D+"w/440_color.png","f":D+"f/440_color.png","c":D+"c/440_color.png","p":D+"c/440_photo.png"}
ims={k:Image.open(v).convert("RGB") for k,v in n.items()}
def strip(box,scale,name,ks="wfcp"):
    a=[ims[k].crop(box).resize((int((box[2]-box[0])*scale),int((box[3]-box[1])*scale)),Image.LANCZOS) for k in ks]
    W=sum(i.width for i in a)+10*len(a); o=Image.new("RGB",(W,a[0].height),(255,255,255)); x=0
    for i in a: o.paste(i,(x,0)); x+=i.width+10
    o.save(name); print(name,o.size)
strip((290,430,480,640),2.4,"six4.png")
strip((520,390,880,680),1.35,"wheel4.png")
