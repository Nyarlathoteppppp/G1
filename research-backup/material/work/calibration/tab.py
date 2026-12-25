import json,numpy as np
R=[json.loads(l) for l in open('/home/user/work/calibration/results.jsonl')]
D={r['key']:r for r in R}
cams=('hdr_front','alphasense_front_center')
def f(r):
    e,s=np.array(r['error']),r['sigma']; ok=s[0]<.3 and s[1]<.3 and s[2]<.3 and s[6]<5 and s[3]<2
    return ("旋转 %.2f°，x/z %.1f/%.1f cm，时间 %.1f ms（%d 步）"%(np.linalg.norm(e[:3]),e[3],e[5],e[6],r['settled_after'])) if ok else "**未收敛**，报告不可观（%d 个方向）"%len(r['unobservable'])
from collections import OrderedDict
names=OrderedDict((k.split('/')[-1],1) for k in D if k.startswith('basin/hdr'))
for n in names: print('|',n,'|',' | '.join(f(D[f'basin/{c}/40/{n}']) for c in cams),'|')
for c in cams:
    E=np.array([D[k]['error'] for k in D if k.startswith(f'basin/{c}') and "未" not in f(D[k])]); print(c,len(E),'mean',E.mean(0).round(3),'std',E.std(0,ddof=1).round(3),'range',np.ptp(E,0).round(3))
    for tag in ('0','mix_medium',''):
        E=np.array([D[k]['error'] for k in D if k.startswith(f'repeat/{c}') and k.endswith(tag) and D[k]['sigma'][3]<2]); print(' repeat',tag,len(E),'mean',E.mean(0).round(3),'std',E.std(0,ddof=1).round(3))
    for w in range(20,121,20):
        a,b=(D[f'repeat/{c}/{w}/{n}'] for n in ('0','mix_medium')); print('  ',w,a['error'][:7],'| start diff',np.round(np.array(a['error'])-b['error'],2)[[0,1,2,3,5,6]].tolist(),a['iterations'],[round(x,2) for x in a['sigma'][3:7]],len(a['unobservable']))
    for k,r in D.items():
        if k.startswith(f'fusion/{c}'): print('  ',k.split('/')[-1],r['calibration'][:7],r['psnr'],r['mae'],r['reproj_p50'],r['tracked'],r['colored_1'])
