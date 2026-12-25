import sys, numpy as np, cv2
for a in sys.argv[1:]:
    z = np.load(a); cv2.imwrite(a[:-3] + "png", z["im"][:, :, ::-1])
