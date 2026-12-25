import json, sys, numpy as np
for f in sys.argv[1:]:
    r = [json.loads(l) for l in open(f) if l.startswith('{')]
    r = [x for x in r if not (x['fallen'] and x['time_s'] < 1)]
    ok = [x for x in r if x['success']]
    t = [x['time_s'] for x in ok]; c = [x['min_clearance_m'] for x in r]; p = [x['min_pedestrian_gap_m'] for x in r if x.get('min_pedestrian_gap_m') is not None]
    d = [x['goal_distance_m'] for x in ok]; pl = [x['path_m'] for x in ok]; v = [x['path_m'] / max(x['time_s'] - 3, .1) for x in ok]
    print(f.split('/')[-1], f"{len(ok)}/{len(r)}", 'time P50/P95/max', np.percentile(t, [50, 95, 100]).round(1), 'path', np.percentile(pl, [50, 100]).round(1), 'speed', np.median(v).round(2), 'min clear', np.min(c).round(3), 'ped min/P50', (np.min(p).round(3), np.median(p).round(2)) if p else None, 'goal max', max(d), 'coll', sum(bool(x['collisions']) for x in r), 'standing', np.percentile([x.get('standing_s', 0) for x in r], [50, 95, 100]).round(1), 'odo max', max(x['odometry_max_cm'] for x in r))
