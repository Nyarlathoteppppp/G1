import sys, json
for l in open(sys.argv[1]):
    try: r=json.loads(l)
    except Exception: print(l.strip()[:400]); continue
    if 'runs' in r: print(r); continue
    print(r['scene'][:6], r['seed'], r['start'], 'OK ' if r['success'] else 'BAD', r['mode'], r['time_s'], 'clear', r['min_clearance_m'], 'ped', r['min_pedestrian_gap_m'], 'hits', len(r['collisions']), 'still', r['standing_s'], 'fallen', r['fallen'], 'odo', r['odometry_max_cm'])
