from PIL import Image
b='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
p=Image.open('/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front/000440.jpeg').convert('RGB'); print(p.size)
f=Image.open('/home/user/wt/main/docs/images/realtime/fusion.en.webp').convert('RGB'); c=Image.open('/home/user/wt/main/docs/images/realtime/calibration.en.webp').convert('RGB'); print(f.size,c.size)
W,H=p.size
# wheel region of the photo panel inside the fusion picture (top left panel 0..556 x 0..277) and of the fused panel
A=f.crop((330,110,440,235)).resize((880,1000),Image.LANCZOS); B=f.crop((1150,190,1480,500)).resize((1064,1000),Image.LANCZOS)
C=c.crop((560,60,845,320)).resize((1096,1000),Image.LANCZOS); D=c.crop((1405,60,1690,320)).resize((1096,1000),Image.LANCZOS)
s=Image.new('RGB',(880+1064+10,2010)); s.paste(A,(0,0)); s.paste(B,(890,0)); s.paste(C.resize((970,885)),(0,1010)); s.paste(D.resize((970,885)),(984,1010)); s.save(b+'wheel_check.png'); print(s.size)
