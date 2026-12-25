import json, sys
for f in sys.argv[1:]:
    for l in open(f):
        if l[0] != "{": print(l.strip()); continue
        r = json.loads(l)
        print(r["camera"], r["from"], r["case"], "knock", r["knock_at"], "conv", r["first_converged"], "err", r["final_error"], "max40", r["max_rot_after_40s"], "chg", r["changes"], r["share"], r["problem"] or "")
        for s in r["said"]: print("     ", s[0], s[1][20:170])
