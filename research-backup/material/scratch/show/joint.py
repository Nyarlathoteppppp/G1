import cv2, numpy as np, sys
d, k = sys.argv[1], sys.argv[2]
ims = [cv2.imread(f"{d}/{k}_{n}.png") for n in ("photo", "lidar", "color")]
cv2.imwrite(sys.argv[3], np.hstack(ims))
