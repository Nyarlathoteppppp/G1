"""Loss decomposition from the published colour_coverage.csv. No private data."""
import csv
rows = {r["clip_id"]: {k: (int(v) if v.isdigit() else v) for k, v in r.items()} for r in csv.DictReader(open("/home/user/G1/fusion/results/colour_coverage.csv"))}
N = 2048386
a, b = rows["1"], rows["2"]
tot = a["retained_points"] + b["retained_points"]
print("merged coloured", tot, f"{tot/N:.4%}", "overlap", a["multiview_points"] + b["multiview_points"] - tot)
for r in (a, b):
    print(r["input"], "eligible", f'{r["eligible_frames"]}/{r["frames"]} = {r["eligible_frames"]/r["frames"]:.1%}', "candidate", f'{r["candidate_points"]/N:.2%}', "multiview keep", f'{r["multiview_points"]/r["candidate_points"]:.1%}', "lost", r["candidate_points"] - r["multiview_points"])
# candidate union is not published: bound it
lo = max(a["candidate_points"], tot); hi = a["candidate_points"] + b["candidate_points"] - 17358
print("candidate union bounds", lo, hi, f"{lo/N:.2%} .. {hi/N:.2%}")
for u in (lo, hi):
    c = N - u; m = u - tot; miss = N - tot
    print(f"  union {u}: candidate-stage loss {c} ({c/N:.2%} of map, {c/miss:.1%} of uncoloured); multi-view loss {m} ({m/N:.2%} of map, {m/miss:.1%} of uncoloured)")
print("frame doubling 424->848:", f'{a["candidate_points"]}/{404724} = {a["candidate_points"]/404724:.3f}')
