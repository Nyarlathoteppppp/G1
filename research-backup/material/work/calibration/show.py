import json,sys
for l in open('/home/user/work/calibration/results.jsonl'):
    r=json.loads(l); k=r['key']
    if len(sys.argv)>1 and not k.startswith(sys.argv[1]): continue
    if k.startswith(('basin','repeat')): print(k,r['error'][:7],'sig',[round(x,2) for x in r['sigma'][:7]],'it',r['settled_after'],r['iterations'],r['seconds'],r['load'],len(r['unobservable']))
    else: print({a:b for a,b in r.items() if a!='history'})
