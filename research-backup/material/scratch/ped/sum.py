import json,sys
from realtime.benchmarks.encounters import summary
for f in sys.argv[1:]:
    rows=[json.loads(l) for l in open(f)]
    s=summary(rows); n=s["runs"]
    print(f"{f.split('/')[-1]:28s} n {n:4d} arrived {s['arrived']:4d}  runs with contact {s['contact_runs']:3d} ({100*s['contact_runs']/n:4.1f} %)  robot walked into {s['robot_walked_into']:3d}  before release {s['before_it_could_move']:2d}  time {s['time_s_p50_p95']} path {s['path_m_p50']} latched {sum(bool(r['events']) for r in rows)}")
