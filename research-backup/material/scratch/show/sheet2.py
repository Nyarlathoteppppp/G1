import cv2, numpy as np, sys
d = sys.argv[1]; r = []
for k in (160, 200, 260, 300, 400, 440, 520, 640):
    r.append(np.vstack([cv2.imread(f"{d}/{k}_photo.png"), cv2.imread(f"{d}/{k}_color.png")]))
cv2.imwrite(f"{d}/sheet.png", np.vstack([np.hstack(r[:4]), np.hstack(r[4:])]))
