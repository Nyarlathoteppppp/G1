import sys
from PIL import Image
D="/home/user/wt/main/docs/images/realtime/"
for n in ("fusion.en","fusion.zh","calibration.en","calibration.zh","map-growth-still","closed-loop-still"):
    Image.open(D+n+".webp").convert("RGB").save(n+".png")
for n,ks in (("map-growth",(0,1,12,15,40,77)),("closed-loop",(0,1,50,90,101))):
    im=Image.open(D+n+".webp")
    for k in ks:
        im.seek(k); im.convert("RGB").save(f"{n}_{k}.png")
