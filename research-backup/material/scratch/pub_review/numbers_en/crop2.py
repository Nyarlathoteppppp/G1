from PIL import Image
import sys
p=sys.argv[1]; a=Image.open(p).convert("RGB"); print(p,a.size)
