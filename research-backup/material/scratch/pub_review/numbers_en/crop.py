from PIL import Image
a=Image.open("calibration.en.png")
l=a.crop((300,120,460,260)).resize((800,700),Image.LANCZOS); r=a.crop((1130,120,1290,260)).resize((800,700),Image.LANCZOS)
o=Image.new("RGB",(1620,700)); o.paste(l,(0,0)); o.paste(r,(820,0)); o.save("cal_number.png")
l=a.crop((560,40,848,320)).resize((864,840),Image.LANCZOS); r=a.crop((1408,40,1692,320)).resize((852,840),Image.LANCZOS)
o=Image.new("RGB",(1730,840)); o.paste(l,(0,0)); o.paste(r,(876,0)); o.save("cal_wheel.png")
