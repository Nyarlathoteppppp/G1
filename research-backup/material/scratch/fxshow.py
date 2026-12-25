import sys,json,glob
for f in sorted(glob.glob(sys.argv[1])):
    s=open(f).read(); i=s.find('{')
    try: r=json.loads(s[i:s.rfind('}')+1])
    except Exception as e: print(f.split('/')[-1],'ERR',s[-300:]); continue
    o=r['odometry']; print(f.split('/')[-1][3:-4],'OK ' if r['success'] else 'BAD',r['mode'],r['time_s'],'clear',r['min_clearance_m'],'ped',r['min_pedestrian_gap_m'],'goal',r['goal_distance_m'],'hits',len(r['collisions']),'odo max/final',o.get('max_cm'),o.get('final_cm'),'disp',o.get('disputed_scans'),o.get('conflict_scans'),'events',[e for e in r['safety_events'] if 'motion' in e[1] or 'local' in e[1]])
