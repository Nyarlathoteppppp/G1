import cv2, numpy as np, sys
o = sys.argv[1]
a, b, c = (cv2.imread(f"{o}/{d}/440_color.png") for d in ("w", "f", "c"))
r = np.s_[270:560, 0:760]
cv2.imwrite(f"{o}/pair.png", np.vstack([a[r], b[r], c[r]]))
