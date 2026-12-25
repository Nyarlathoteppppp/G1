import json
for x in open("/tmp/claude-0/s/952302915169/scratchpad/fo/multi2.jsonl"):
    r=json.loads(x)
    if not r["success"]:
        print("=====",r["task"],r["seed"],"start",r["start"],"state",r["state"],"time",r["time_s"],"path",r["path_m"],"err",r["error_m"],"gap",r["robot_to_thing_m"],"ruled",r["ruled_out"])
        last=None
        for t,s in r["log"]:
            print(f"  {t:7.2f} (+{0 if last is None else t-last:6.1f})  {s}"); last=t
        print("   remaining until 240 s of simulated time")
