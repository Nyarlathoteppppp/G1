# When does the robot know which velocity case it is? Arithmetic only, with the noise in realtime/tests/test_people.py (track covariance)
import math
sp, sv, person = math.sqrt(0.004), math.sqrt(0.029), 0.15
s = math.hypot(sv, person); L = 1.1 * s
print(f"sigma_p {sp:.3f} m, sigma_v {sv:.3f} m/s, s {s:.3f}, distance between the centre and ring 1 {L:.3f} m/s, ring 2 {2*L:.3f} m/s")
for name, dv in (("ring 1", L), ("ring 2", 2 * L), ("stops from 1.0", 1.0), ("turns round at 1.0", 2.0)):
    for k in (2, 3):
        print(f"{name:20s} dv {dv:.2f} m/s: positions differ by {k} sigma after {k * math.sqrt(2) * sp / dv:.2f} s")
for W in (30, 40, 50):
    print("W", W, "jump per case: centre %.1f, ring1 %.2f, ring2 %.2f" % (W * .30, W * .0638, W * .0529))
# how deep a contact can hide between two samples 0.24 s apart
for v in (1.2, 1.8):
    d = v * 0.24
    for R in (0.42, 0.52):
        print(f"relative speed {v}: {d:.2f} m per step, circle {R}: up to {R - math.sqrt(R*R - d*d/4):.3f} m deep contact unseen")
# ISO 13855 style distance for the G1
for T in (0.5, 1.1):
    print(f"T {T}: K T = {1.6*T:.2f} m, with C=1.2 -> {1.6*T+1.2:.2f} m; plus robot 0.6 m/s for T -> {1.6*T+0.6*T+1.2:.2f}")
