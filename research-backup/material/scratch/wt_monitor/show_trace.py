import json, sys
name, lo, hi, every = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
for line in open(sys.argv[5] if len(sys.argv) > 5 else "traces.jsonl"):
    r = json.loads(line)
    if r["name"] != name: continue
    print(r["data"], r["name"], "knock", r["knock"])
    for x in [x for x in r["trace"] if lo <= x[0] <= hi][::every]:
        d, s, e = x[3], x[4], x[5]
        print(f"  {x[0]:6.1f} L{x[1]} {x[2]:10s} dev {d[0]:5.2f} {d[1]:5.2f} {d[2]:5.2f} cm {d[3]:5.1f} {d[4]:5.1f} {d[5]:5.1f} ms {d[6]:6.1f} | sig {s[0]:.2f} {s[1]:.2f} {s[2]:.2f} cm {s[3]:.1f} {s[4]:.1f} {s[5]:.1f} ms {s[6]:.1f} | err {e[0]:5.2f} {e[1]:5.2f} {e[2]:5.2f} cm {e[3]:5.1f} {e[4]:5.1f} {e[5]:5.1f} ms {e[6]:5.1f} {'LOST' if x[6] else ''} chg {x[7]} {'settled' if x[8] else ''} susp {x[10]}")
