import sys
from PIL import Image
for a in sys.argv[2:]:
    im = Image.open(a).convert("RGBA"); b = Image.new("RGBA", im.size, (255, 255, 255, 255)); b.alpha_composite(im); b.convert("RGB").save(f"{sys.argv[1]}/{a.rsplit('/', 1)[1][:-5]}.png")
