"""Puts the frames of an animation together.   compose.py hero|sim FRAMES OUT.webp QUALITY [GROW.npz]"""
import sys
from pathlib import Path
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
what, frames, out, quality = sys.argv[1], Path(sys.argv[2]), sys.argv[3], int(sys.argv[4])
I = "/usr/share/fonts/opentype/inter/Inter-%s.otf"; N = "/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc"
F = lambda size, bold: (ImageFont.truetype(I % ("SemiBold" if bold else "Medium"), size), ImageFont.truetype(N % ("Bold" if bold else "Regular"), size - 1, index=2))
big, small = F(25, True), F(15, False)
def write(d, x, y, text, fonts, fill):
    """Latin and digits in Inter, the rest in Noto; y is the baseline."""
    run, kind = "", None
    for ch in text + "\0":
        k = ord(ch) > 0x2E80
        if ch == "\0" or (kind is not None and k != kind):
            f = fonts[kind]; d.text((x, y), run, font=f, fill=fill, anchor="ls"); x += d.textlength(run, font=f); run = ""
        run += ch; kind = k
    return x
WORDS = {"None": ("开机", "starting"), "asking": ("开始", "starting"), "exploring": ("探索没到过的地方", "exploring"), "scanning": ("去看没看过的墙面", "looking at unseen surfaces"), "looking": ("朝疑似目标走", "following a clue"), "approaching": ("走近", "approaching"), "checking": ("核对", "checking"), "found": ("找到灭火器", "found it")}
D = "/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front"
people = {19, 23, 25, 27, 29, 31, 51, 53, 55, 57, 59, 63, 65, 95, 105, 111, 113, 115, 121, 149, 159, 161, 163}
def shade(im, height=120):
    """Darkens the bottom softly, so that the text is readable on any map."""
    a = np.asarray(im).astype(np.float32); k = np.linspace(0, 0.82, height)[:, None, None] ** 1.2
    a[-height:] = a[-height:] * (1 - k) + np.array([5, 19, 30], np.float32) * k
    return Image.fromarray(a.round().astype(np.uint8))
files = sorted(frames.glob("*.npz")); ims = []; held = None; kept = 0
if what == "hero":
    files = [f for f in files if int(f.stem) <= 153]
    grow = np.load(sys.argv[5]); index = grow["image"][grow["n"]]; walked, last, length = [0.0], grow["way"][0], 0.0
    for a in grow["way"].astype(float)[1:]:                         # in steps of 0.2 m, so that the sway of the body does not count
        d = float(np.linalg.norm(a - last))
        if d >= 0.2: length += d; last = a
        walked.append(length)
for f in files:
    z = np.load(f); im = shade(Image.fromarray(z["im"])); W, H = im.size; d = ImageDraw.Draw(im, "RGBA")
    if what == "hero":
        i = int(f.stem)
        kept += i in people and held is not None
        if i not in people or held is None:
            p = cv2.imread(f"{D}/{min(int(index[i]) - 1, 3407):06d}.jpeg")[:, :, ::-1]; held = Image.fromarray(cv2.resize(p, (276, 184), interpolation=cv2.INTER_AREA)[14:170])
        x, y = W - 276 - 18, H - 156 - 18
        d.rectangle((x - 3, y - 3, x + 276 + 2, y + 156 + 2), fill=(255, 255, 255, 235)); im.paste(held, (x, y))
        write(d, 22, H - 41, f"{float(z['t']):.0f} s    {walked[int(grow['n'][i])]:.0f} m    {int(z['total']) / 1e6:.2f} M voxels", big, (255, 255, 255))
        write(d, 22, H - 16, "Real recording, legged robot: GrandTour dataset, CC BY-SA 4.0", small, (172, 190, 200))
    else:
        s = str(z["search"]); a, b = WORDS[s]
        write(d, 22, H - 41, f"{float(z['t']):.0f} s    {float(z['way']):.0f} m    {a} {b}", big, (255, 255, 255))
        write(d, 22, H - 16, "Simulation: MuJoCo with the public model of the Unitree G1 (BSD-3-Clause)", small, (172, 190, 200))
    ims.append(im)
print(len(ims), "frames", ims[0].size, "previous picture kept in", kept)
ims[-1].save(out[:-5] + "-still.webp", quality=82, method=6); ims[len(ims) // 2].save(out[:-5] + "_mid.png"); ims[-1].save(out[:-5] + "_last.png")
# The finished picture comes first: it is what a reader sees who gets no animation, and it says what is going to grow.
ims[-1].save(out, save_all=True, append_images=ims, duration=[1400] + [110] * (len(ims) - 1) + [2400], loop=0, quality=quality, method=6, minimize_size=False)
print(Path(out).stat().st_size / 1e6, "MB")
