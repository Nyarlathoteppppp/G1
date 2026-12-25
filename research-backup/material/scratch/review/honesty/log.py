import json, sys
for x in open('fo/multi2.jsonl'):
    r=json.loads(x)
    if (r['task'],r['seed']) in (('new',9),('moved',7),('moved',8)):
        print('=====',r['task'],r['seed'],r['state'],'path',r['path_m'],'err',r['error_m'])
        last=0
        for t,s in r['log']:
            print(f"  {t:7.2f} (+{t-last:5.1f})  {s}"); last=t
        print('   end +',round(240-6.8-last,1))
