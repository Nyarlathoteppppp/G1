# gtcmp.py good.npy bad.npy: where the second run leaves the first one
import sys,numpy as np
np.set_printoptions(precision=3,suppress=True,linewidth=200)
a,b=(np.load(f) for f in sys.argv[1:3]); d=np.linalg.norm(a[:,10:13]-b[:,10:13],axis=1)
for lim in (0.03,0.05,0.1,0.2,0.5,1.0): print(lim,'first at scan',int(np.argmax(d>lim)) if (d>lim).any() else None,end=' | ')
print(); i=int(np.argmax(d>float(sys.argv[3]) if len(sys.argv)>3 else d>0.1)); w=int(sys.argv[4]) if len(sys.argv)>4 else 25
print('scan  d | weak ign matched/of nrm sigma | profiles used | kept ratio | sRot sVel sBg | speed   (good run in brackets)')
for k in range(max(0,i-w),min(len(a),i+w)):
    f=lambda r:f"w{int(r[4])} i{int(r[5])} m{int(r[6])}/{int(r[7])} n{r[8]:.2f} s{r[9]:.3f} | {int(r[16])}/{int(r[17])} | k{r[18]:.0f} r{r[19]:.1f} | {np.degrees(r[20]):.2f}deg {r[21]:.3f} {np.degrees(r[22]):.3f} | v{np.linalg.norm(r[13:16]):.2f} {'REJ' if r[3] else ''}"
    print(int(b[k,0]),f'{d[k]:.3f}',f(b[k]),'   [',f(a[k]),']')
