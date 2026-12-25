import json
for f in ('md/eval_crossing.jsonl','md/eval_crossing3.jsonl'):
    for x in open(f):
        r=json.loads(x)
        if r['usage'] in ('none','reference') and (r['collisions'] or r['fallen'] or not r['success']):
            print(f, r['usage'], r['delay'], 'seed', r['seed'], 'mode', r['mode'], 'fallen', r['fallen'], 't', r['time_s'], 'gap', r['min_pedestrian_gap_m'], r['collisions'])
