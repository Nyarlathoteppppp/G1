import json,numpy as np
W='/home/user/work/calibration/'
R={json.loads(l)['key']:json.loads(l) for l in open(W+'results.jsonl')}
S={json.loads(l)['key']:json.loads(l) for l in open(W+'stream3.jsonl')}
C=('hdr_front','alphasense_front_center')
def conv(r):
    s=r['sigma']; return max(s[:3])<.3 and s[6]<5 and s[3]<2
print('repeat converged',[conv(r) for k,r in R.items() if k.startswith('repeat')].count(True))
p='/home/user/G1/docs/realtime/calibration.md'; s=open(p).read()
def rep(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:50]); s=s.replace(a,b)
rep('括号内为误差从此稳定在 0.1°/1 ms 内（相对最终值为零点的参考标定）所需的迭代步数，未达到该条件时为全部步数。','括号内是与最终结果之差从此小于每轴 0.1°、1 ms 所需的迭代步数。')
N={'0':'无','rot':'旋转 %s°','trans':'平移 %s cm','time':'时间 %s ms','mix_small':'0.5°+1 cm+5 ms','mix_medium':'1°+3 cm+20 ms','mix_medium_neg':'−1°−3 cm−20 ms','mix_large':'2°+5 cm+50 ms','mix_large_neg':'−2°−5 cm−50 ms'}
def name(n):
    if n in N: return N[n]
    for k in ('rot','trans','time'):
        if n.startswith(k): return N[k]%n[len(k):].replace('-','−')
m=lambda x:x.replace('-','−')
def f(r):
    e=r['error']
    return m('%.2f°，%.1f/%.1f cm，%.1f ms（%d）'%(np.linalg.norm(e[:3]),e[3],e[5],e[6],r['settled_after'])) if conv(r) else '不收敛，%d 个方向不可观'%len(r['unobservable'])
names=[k.split('/')[-1] for k in R if k.startswith('basin/hdr')]
rep('@@BASIN@@','| 注入 | hdr_front：旋转、x/z、时间误差 | alphasense：同左 |\n| --- | --- | --- |\n'+'\n'.join('| %s | %s | %s |'%(name(n),*(f(R[f'basin/{c}/40/{n}']) for c in C)) for n in names))
rep('@@SCRATCH@@','\n'.join(m('| %s %d–%d s | %.2f°，%.1f ms | %.2f°，%.1f/%.1f cm，%.1f ms |'%(c.split('_')[0],*r['window'],np.linalg.norm(r['coarse_error'][:3]),r['coarse_error'][6],np.linalg.norm(r['error'][:3]),r['error'][3],r['error'][5],r['error'][6])) for c in C for w in (20,50,80) for r in [R[f'scratch/{c}/{w}']]))
rows=['| 相机 / 初始误差 | 旋转 < 0.3° | 旋转 < 0.15° | 时间 < 3 ms | 60 s 末误差：旋转、x/y/z、时间 | 首次 `converged` |','| --- | --- | --- | --- | --- | --- |']
for c in C:
    for n in ('0','mix_medium','mix_medium_neg','mix_large'):
        r=S[f'stream/{c}/40/{n}']; e=r['final']['error']; assert not r['changes']
        rows.append(m('| %s，%s | %.0f s | %.0f s | %.0f s | %.2f°，%.1f/%.1f/%.1f cm，%.1f ms | %s |'%(c.split('_')[0],name(n),r['rot_below_0.3deg_s'],r['rot_below_0.15deg_s'],r['time_below_3ms_s'],np.linalg.norm(e[:3]),e[3],e[4],e[5],e[6],'未达到（y 不可观）' if r['first_converged_s'] is None else '%.0f s'%r['first_converged_s'])))
rep('@@STREAM@@','\n'.join(rows))
for c in C:
    r=S[f'stream/{c}/40/knock']; print(c,r['knock'],r['changes'],r['rot_below_0.3deg_s'],r['final'],[(h['t'],h['health']) for h in r['history'] if h['health']=='suspect'][:3],[ (h['t'],round(float(np.linalg.norm(h['error'][:3])),2)) for h in r['history'][-60::6]])
fu=['0','rot0.25','rot0.5','rot1','rot2','trans1','trans3','trans5','time5','time20','time50','mix_medium']
g=lambda r:'%.2f dB / %.1f%% / %.2f px'%(r['psnr'],100*r['colored_1'],r['reproj_p50'])
rep('@@FUSION@@','\n'.join('| %s | %s | %s |'%(name(n),*(g(R[f'fusion/{c}/80/{n}']) for c in C)) for n in fu))
for c in C:
    print(c,R.get(f'fusion/{c}/80/estimate')); print(R.get(f'cost/{c}/40')); print([ (k,r['ms_p50_p95_p99_max'],r['load']) for k,r in S.items() if c in k])
json.dump(s,open(W+'doc_new.json','w'))
rep('@@KNOCK@@','''- **安装改变**：在第 30 s 让外参真的跳变 1°（改写里程计的 IMU 系实现，跨越该时刻的图像对因此互相矛盾，与真实磕碰相同）。两台相机分别在 2 s 与 4 s 后首次报 `suspect`，11 s（alphasense）与 24 s（hdr）后确认；确认后旋转误差在 0–11 s 内回到 0.3° 以下。其余 8 次无敲击的运行没有误判。样本只有每台相机一次，不能给出检出率。''')
rep('- 该测试相机前 5 s 左右数据不足，不更新。\n','- 开始约 5 s 数据不足，不更新。\n')
rep('@@ESTIMATE@@','''- 用 4.1 的估计值（40–60 s 求得，在 80–110 s 评分）：hdr 26.88 dB，参考标定 26.89 dB；alphasense 23.24 对 23.28 dB。即自标定达到与数据集标定相同的着色质量，没有更好。''')
rep('@@COST@@','''本机 4 核 x86 虚拟机、单线程、Python + numpy，**有负载**（系统平均负载约 5–6），只能当上界参考；没有在 G1 机载计算机上测过。

| 项目 | P50 / P95 / P99 / 最大（ms） | 样本 |
| --- | --- | --- |
| `CameraTracker.offer`，hdr 960×640，每 0.5 s 一次 | 66 / 110 / 120 / 130 | 109 |
| `ColorMap.integrate`，不累积标定和，hdr / alphasense | 11.5 / 30.3 / 35.3 / 38.4；11.0 / 24.1 / 27.4 / 35.4 | 379 |
| 同上，每帧 3000 点累积 `calibration_sums` | 13.9 / 29.3 / 31.9 / 32.7；11.5 / 18.1 / 22.7 / 26.5 | 379 |

标定折算约占一个核的 13%（66 ms / 500 ms），放在后台线程。`offer` 之外，调用方还要合并约 ±1 s 点云并做 3 cm 稀疏，这部分没有计入。标定和的累积对着色耗时的影响小于负载引起的波动（P50 增加约 0.5–2.4 ms，P95 反而更低）。`refine()` 处理 20 s 数据在负载 11–21 时用 7–77 s。''')
assert '@@' not in s
open(p,'w').write(s)
