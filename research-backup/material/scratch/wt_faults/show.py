import json, sys
for p in sys.argv[1:]:
    for l in open(p):
        r = json.loads(l)
        print(f"== {r['scene']} {r['case']} seed {r['seed']}: {r['result']} {r['time_s']} s, {r['goal_distance_m']} m | stop {r['stopped_after']} walked {r['walked_m']} active {r['active_after']} moving {r['moving_after']} armed {r['armed']} rec {r['recoveries_in_fault']}/{r['recoveries']} restarts {r['odometry_restarts']}/{r['recognised']} color {r['color_gap_s']}/{r['color_back_s']} map {r['map_error_cm']} wall {r['wall_s']}")
        print("     ", r["reasons"], r["notes"], r["contacts"])
        print("     ", r["events"][:14]); print("     ", r["timeline"][:16])
