import numpy as np, glob, json
A = "/tmp/claude-0/s/952302915169/scratchpad/design/audit/"
R = np.concatenate([np.load(f) for f in sorted(glob.glob(A + "counter_1*.npy"))])
F = {}
for l in open("/tmp/claude-0/s/952302915169/scratchpad/ped/full/blind_crossing_1000.txt"):
    if l.startswith("{"):
        r = json.loads(l)
        if "seed" in r: F[r["seed"]] = r
# cut what comes after a contact
keep = np.ones(len(R), bool)
for s, r in F.items():
    c = [x["t"] for x in r["collisions"] if x["t"] > 6.2]
    if c: keep &= ~((R[:, 0] == s) & (R[:, 1] > min(c)))
R = R[keep]
rec, V = R[:, 4:7], {"as recorded map": R[:, 7:11], "without ghosts": R[:, 11:15], "without cells under people": R[:, 15:19], "without ghosts, unknown free": R[:, 19:23]}; dw = R[:, -1]; near = R[:, 3]
sp = lambda c: np.hypot(c[:, 0], c[:, 1])
print(len(R), "calls; the repeated command equals the recorded one within 0.1 m/s in", np.mean(np.hypot(*(rec[:, :2] - V["as recorded map"][:, :2]).T) < .1).round(3), "| ghosts in the window", (R[:, 2] > 0).mean().round(2), "within 1 m", (near < 1).mean().round(2))
base = V["as recorded map"]
for name, m in (("all calls", np.ones(len(R), bool)), ("walker 0/2 within 2 m", dw < 2), ("ghost within 1 m", near < 1)):
    print(name, "n", m.sum())
    for k, c in V.items(): print(f"   {k:30s} forward speed {c[m, 0].mean():.3f}, speed {sp(c)[m].mean():.3f}, stands {np.mean(sp(c)[m] < .05):.3f}, sideways > 0.2: {np.mean(np.abs(c[m, 1]) > .2):.3f}, decision differs > 0.2 m/s {np.mean(np.hypot(*(c[m, :2] - base[m, :2]).T) > .2):.3f}")
# lost way: forward speed that ghosts take away, per run
for s in np.unique(R[:, 0]):
    m = R[:, 0] == s; print(int(s), "seconds of decision with a loss > 0.2 m/s:", round(float((sp(V["without ghosts"])[m] - sp(base)[m] > .2).sum() * .1), 1), "of", round(m.sum() * .1, 1), "| forward way lost", round(float((V["without ghosts"][m, 0] - base[m, 0]).sum() * .1), 2), "m", "contact" if any(x["t"] > 6.2 for x in F[int(s)]["collisions"]) else "")
