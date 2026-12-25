from PIL import Image, ImageDraw
im=Image.open('/home/user/wt/main/docs/images/realtime/map-growth.webp'); W=[]
for k in (10,30,75,72,36):
    im.seek(k); a=im.convert('RGB').crop((905,382,1188,546)).resize((283*3,164*3),Image.LANCZOS); lab=im.convert('RGB').crop((0,490,420,560)).resize((420,70)); c=Image.new('RGB',(849,570)); c.paste(a,(0,0)); c.paste(lab,(0,496)); ImageDraw.Draw(c).text((430,520),f'frame {k}',fill='white'); W.append(c)
s=Image.new('RGB',(849*2+10,580*3)); 
for i,c in enumerate(W): s.paste(c,((i%2)*859,(i//2)*580))
s.save('/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/verify_people.png'); print(s.size)
