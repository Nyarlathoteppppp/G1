import json,sys
for n in ("control","mapping"):
    try: d=json.load(open(f"{sys.argv[1]}/{n}.json"))
    except Exception as e: print(n,e); continue
    print("==",n,json.dumps(d["status"],ensure_ascii=False)[:420])
    for k,v in d["stages_ms"].items(): print(f"  {k:22}{v['n']:7}{v['p50']:9.2f}{v['p95']:9.2f}{v['p99']:9.2f}{v['max']:9.2f}")
    print("  events",d["events"])
