import sys, numpy as np, cv2; sys.path.insert(0, '/home/user/G1')
from realtime.visualization.plan_view import PlanView
d = np.load(sys.argv[1]); tr = d['trace']; g = d['grid']; o = d['grid_origin']; c = float(d['grid_cell']); T = d['T_true_map']
v = PlanView(g, o, c, 6); inv = np.linalg.inv(T); P = np.column_stack([tr[:, 1:3], np.zeros(len(tr)), np.ones(len(tr))]) @ inv.T
v.line(P[:, :2], (200, 80, 0), 2); v.line(d['path'], (0, 140, 0), 2)
for i in range(0, len(tr), 50): v.disc(P[i, :2], 0.05, (0, 0, 200)); q = v.px(P[i, :2])[0]; cv2.putText(v.img, f"{tr[i,0]:.0f}", (int(q[0]) + 4, int(q[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 200), 1, cv2.LINE_AA)
cv2.imwrite(sys.argv[2], v.img); print(v.img.shape, tr.shape)
