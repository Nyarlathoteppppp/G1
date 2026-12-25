import numpy as np
from PIL import Image
M=np.array([[0.367322,0.860646,-0.227968],[0.280085,0.672501,0.047413],[-0.011820,0.042940,0.968881]])
def sim(im):
    c=np.asarray(im.convert('RGB')).astype(float)/255; c=np.where(c<=0.04045,c/12.92,((c+0.055)/1.055)**2.4)@M.T; c=np.clip(c,0,1)
    return Image.fromarray((np.where(c<=0.0031308,12.92*c,1.055*c**(1/2.4)-0.055)*255+0.5).astype(np.uint8))
b='/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/'
fs=[Image.open(b+f'closed-loop/{k:03d}.png').convert('RGB') for k in (30,62)]
s=Image.new('RGB',(1200*2,600*2)); 
for i,f in enumerate(fs): s.paste(f,(0,600*i)); s.paste(sim(f),(1200,600*i))
s.save(b+'cvd_sim.png')
