"""The two comparisons of the README.   stills.py HI OUTDIR"""
import sys
from pathlib import Path
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
src, out = Path(sys.argv[1]), Path(sys.argv[2])
I = "/usr/share/fonts/opentype/inter/Inter-SemiBold.otf"; N = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
def label(im, x, y, text, size=24):
    d = ImageDraw.Draw(im, "RGBA"); zh = any(ord(c) > 0x2E80 for c in text)
    f = ImageFont.truetype(N, size, index=2) if zh else ImageFont.truetype(I, size)
    w = d.textlength(text, font=f); h = size + 16
    d.rounded_rectangle((x, y - h, x + w + 24, y), 6, fill=(5, 19, 30, 205)); d.text((x + 12, y - h / 2 + 1), text, font=f, fill=(255, 255, 255), anchor="lm")
def credit(im):
    d = ImageDraw.Draw(im, "RGBA"); f = ImageFont.truetype(I, 15); t = "Data: GrandTour, CC BY-SA 4.0"; w = d.textlength(t, font=f)
    d.rounded_rectangle((im.width - w - 26, im.height - 36, im.width - 10, im.height - 10), 5, fill=(5, 19, 30, 190)); d.text((im.width - w - 18, im.height - 23), t, font=f, fill=(205, 217, 224), anchor="lm")
def part(path, box, size):
    im = Image.open(path).convert("RGB"); W, H = im.size
    return im.crop(tuple(int(round(b * s)) for b, s in zip(box, (W, H, W, H)))).resize(size, Image.LANCZOS)
G = 8
crop = (0, 0.225, 1, 0.975)
T = {"zh": ("照片，没有参与融合", "同一视角，只有雷达", "同一视角，融合后的地图", "相机装歪 2°，直接融合", "系统自己标定后再融合"), "en": ("Photo, not used for the map", "Same view, LiDAR alone", "Same view, the fused map", "Camera 2° off, fused as it is", "Fused after it calibrated itself")}
for lang, t in T.items():
    small, large = (556, 278), (1128, 564)
    im = Image.new("RGB", (556 + G + 1128, 564), (255, 255, 255)); m = Image.new("L", im.size, 0)
    for p, xy, s in (("c/440_photo.png", (0, 0), small), ("c/440_lidar.png", (0, 278 + G), small), ("c/440_color.png", (556 + G, 0), large)):
        im.paste(part(src / p, crop, s), xy); m.paste(255, (*xy, xy[0] + s[0], xy[1] + s[1]))
    label(im, 14, 278 - 14, t[0]); label(im, 14, 564 - 14, t[1]); label(im, 556 + G + 16, 564 - 16, t[2], 30); credit(im)
    im.putalpha(m); im.save(out / f"fusion.{lang}.webp", quality=88, method=6)
    a = (842, 340); im = Image.new("RGB", (842 * 2 + G, 340), (255, 255, 255)); m = Image.new("L", im.size, 0); w, h = 0.80, 0.80 * 960 * 340 / 842 / 640
    for p, x in (("w/440_color.png", 0), ("f/440_color.png", 842 + G)):
        im.paste(part(src / p, (0, 0.905 - h, w, 0.905), a), (x, 0)); m.paste(255, (x, 0, x + 842, 340))
    label(im, 16, 340 - 16, t[3], 26); label(im, 842 + G + 16, 340 - 16, t[4], 26); credit(im)
    im.putalpha(m); im.save(out / f"calibration.{lang}.webp", quality=88, method=6)
for f in sorted(out.glob("*.webp")): print(f.name, round(f.stat().st_size / 1e3), "kB", Image.open(f).size)
