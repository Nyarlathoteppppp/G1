import sys,json
for l in open(sys.argv[1]):
    if not l.startswith('{') : continue
    r=json.loads(l)
    print(f"{r['task']:6s} {r['seed']:2d} {'ok ' if r['success'] else 'BAD'} {str(r['state']):11s} dur {r['duration_s']} path {r['path_m']} err {r['error_m']} out {r['ruled_out']} things {r['things']} map {r['map_error_cm']} cm clear {r['min_clearance_m']} {'COLLISION '+str(r['collisions']) if r['collisions'] else ''} wall {r['wall_s']}")
    if (len(sys.argv)>2 or not r['success']):
        for t in r['log'] or []: print('        ',t)
