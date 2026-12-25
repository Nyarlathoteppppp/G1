import sys, numpy as np, cv2
D = "/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front"
z = np.load(sys.argv[1]); n = len(z["t"]); order = list(range(1, n, 2)) + ([n - 1] if (n - 2) % 2 else [])
rows, row = [], []
for i in order:
    k = min(int(z["image"][z["n"][i]]) - 1, 3407); im = cv2.resize(cv2.imread(f"{D}/{k:06d}.jpeg"), (300, 200), interpolation=cv2.INTER_AREA)
    cv2.putText(im, f"{i}:{k}", (6, 194), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA); row.append(im)
    if len(row) == 10: rows.append(np.hstack(row)); row = []
if row: rows.append(np.hstack(row + [np.zeros_like(row[0])] * (10 - len(row))))
a = np.vstack(rows); h = len(rows) // 2 * 200
cv2.imwrite(sys.argv[2] + "_1.jpg", a[:h]); cv2.imwrite(sys.argv[2] + "_2.jpg", a[h:]); print(len(order), a.shape)
