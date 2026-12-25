import json
for l in open('/home/user/work/calibration/heldout.jsonl'):
    r=json.loads(l); print(r['key'],r['changes'],r['rot_below_0.3deg_s'],r['rot_below_0.15deg_s'],r['time_below_3ms_s'],r['first_converged_s'],r['final']['health'],r['final']['error'][:7],[round(x,2) for x in r['final']['sigma'][3:6]],r['ms_p50_p95_p99_max'],r['load'])
