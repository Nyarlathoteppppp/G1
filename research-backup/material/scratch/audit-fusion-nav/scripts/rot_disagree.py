"""Which trajectory is inconsistent with the image matches where COLMAP and Map2 disagree in rotation?
Published files only: map2/results/check.csv (per-frame rotation difference after one global alignment) and
map2/results/reprojection.csv (Map2 depth+pose against COLMAP *two-view* inlier matches, independent of COLMAP poses)."""
import csv
R = "/home/user/G1/map2/results/"
ang = {int(r["sample_1based"]): float(r["angle_deg"]) for r in csv.DictReader(open(R + "check.csv"))}
rows = [(int(r["frame_1based"]), int(r["to_frame"]), int(r["matches"]), float(r["median_px"]), float(r["p90_px"])) for r in csv.DictReader(open(R + "reprojection.csv"))]
fx = 420.
print("lower bound on relative-rotation disagreement |ang_j-ang_i|, and Map2 reprojection error for the same pair (px at 512x288, 1 deg ~ %.1f px)" % (fx * 3.14159 / 180))
for step in (1, 4, 8):
    sel = [(abs(ang[j] - ang[i]), i, j, m, a, b) for i, j, m, a, b in rows if j - i == step and i in ang and j in ang]
    sel.sort(reverse=True)
    print(f"step {step}: pairs with matches {len(sel)}")
    for lb, i, j, m, a, b in sel[:8]:
        print(f"   {i:2d}->{j:2d}  disagreement >= {lb:5.2f} deg (~{lb*fx*3.14159/180:5.0f} px)  matches {m:4d}  Map2 median {a:6.2f} px  p90 {b:6.2f} px")
have8 = {(i, j) for i, j, *_ in rows}
print("pairs without any verified match, step 8, frames 20..40:", [(i, i + 8) for i in range(20, 33) if (i, i + 8) not in have8])
print("pairs without any verified match, step 4, frames 20..40:", [(i, i + 4) for i in range(20, 37) if (i, i + 4) not in have8])
print("cumulative |change| 24->33 via step-1 pairs: >= %.2f deg; Map2 step-1 medians in 24..33:" % sum(abs(ang[i+1]-ang[i]) for i in range(24, 33)), [round(a, 2) for i, j, m, a, b in rows if j - i == 1 and 24 <= i < 33], "matches", [m for i, j, m, a, b in rows if j - i == 1 and 24 <= i < 33])
