import json,numpy as np
A={r['key']:r for r in map(json.loads,open('/home/user/work/calibration/stream3.jsonl')) if 'history' in r}
B={r['key']:r for r in map(json.loads,open('/home/user/work/calibration/review/stream4.jsonl'))}
for k in sorted(B):
    a,b=A[k],B[k]
    print(k)
    for n,r in (('old',a),('new',b)):
        e=np.array(r['final']['error']); h=[x for x in r['history']]
        print('   ',n,r['rot_below_0.3deg_s'],r['rot_below_0.15deg_s'],r['time_below_3ms_s'],'rot %.2f'%np.linalg.norm(e[:3]),'xyz',e[3:6].round(1),'t %.1f'%e[6],'conv',r['first_converged_s'],sum(x['health']=='converged' for x in h),'susp',[x['t'] for x in h if x['health']=='suspect'][:1],sum(x['health']=='suspect' for x in h),'ch',r['changes'],r['ms_p50_p95_p99_max'],r['load'])
