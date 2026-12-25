import json, sys
for f in sys.argv[1:]:
    rows = [json.loads(l) for l in open(f) if l.startswith("{")]
    if not rows: continue
    head = rows[0]; q = [r for r in rows if "query" in r]
    hit1 = [r for r in q if r["present"] and r.get("to_box_m") and r["to_box_m"][0] < .3]; hit3 = [r for r in q if r["present"] and r.get("to_box_m") and min(r["to_box_m"]) < .3]
    absent = sorted(((r["score"][0] if r["score"] else 0), r["query"]) for r in q if not r["present"])[::-1]
    print(f.split("/")[-1], "things", head["things"], "missing", head.get("missing"), "add_ms", head["add_ms"]["p50"], "first right", len(hit1), "in the first three", len(hit3), "of", sum(1 for r in q if r["present"]), "absent", absent[:5])
    print("    wrong first:", [(r["query"][:30], r["score"][0], r["to_box_m"]) for r in q if r["present"] and r not in hit1])
