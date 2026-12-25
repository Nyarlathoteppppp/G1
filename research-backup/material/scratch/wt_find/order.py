"""moved runs: when the old place was found empty, when the old surfaces were looked at again, and what came between."""
import json, re, sys
for f in sys.argv[1:]:
    print(f.split("/")[-1])
    for r in map(json.loads, filter(lambda l: l.startswith("{"), open(f))):
        if r["task"] != "moved" or "log" not in r: continue
        L = r["log"]; gone = next((t for t, s in L if "it is gone" in s), None); again = next((t for t, s in L if s.startswith("looking again")), None)
        if gone is None: print(f"   seed {r['seed']}: found on the way after {r['duration_s']} s"); continue
        rate = [(float(m.group(1)), float(m.group(2))) for t, s in L if gone < t and (again is None or t < again) for m in [re.match(r"looking at ([\d.]+) m of surface from \(.*?\), ([\d.]+) m/s", s)] if m]
        after = [float(m.group(1)) for t, s in L if again is not None and t > again for m in [re.match(r"looking at [\d.]+ m of surface from \(.*?\), ([\d.]+) m/s", s)] if m]
        print(f"   seed {r['seed']}: empty at {gone:.0f} s, old surfaces from {'never' if again is None else f'{again:.0f} s'}, end {r['duration_s'] or 240} s {'' if r['success'] else 'NOT FOUND'}; between: {sum(g for g, _ in rate):.1f} m at {[v for _, v in rate]} m/s; after: {after}")
