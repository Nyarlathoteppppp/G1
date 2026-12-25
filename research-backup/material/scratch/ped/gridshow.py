import json, sys
o = json.load(open(sys.argv[1])); others = [(f.split("/")[-1][:-5], json.load(open(f))) for f in sys.argv[2:]]
D = (1.4, 1.8, 2.2, 2.6, 3.0, 3.6, 4.4)
for v in (0.8, 1.2):
    for name, r in [("best possible", o)] + others:
        print(f"person {v} m/s, {name}: smallest gap [m]; rows: robot before(-)/beyond(+) the line, columns: distance of the person"); print("        " + "".join(f"{d:7.1f}" for d in D))
        for x in (-1.6, -1.2, -0.9, -0.7, -0.5, -0.3, 0.0, 0.3):
            print(f"  {x:5.1f} " + "".join(f"{r[f'{x},{d},{v}'][0]:6.2f}" + ("*" if r[f"{x},{d},{v}"][0] < 0.0 <= o[f"{x},{d},{v}"][0] else "+" if r[f"{x},{d},{v}"][0] < 0 else " ") for d in D))
for name, r in others:
    print(name, "contact", sum(k[0] < 0 for k in r.values()), "avoidable", sum(r[k][0] < 0 <= o[k][0] for k in r), "of which with 5 cm to spare", sum(r[k][0] < 0 and o[k][0] >= 0.05 for k in r), "| within 5 cm", sum(k[0] < 0.05 for k in r.values()), "| gained way", round(sum(k[1] for k in r.values()) / len(r), 2), "| ms p95", round(max(k[2] for k in r.values()), 1))
