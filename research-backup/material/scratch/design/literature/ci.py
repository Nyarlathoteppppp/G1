# Clopper-Pearson interval by bisection, no extra packages
from math import comb
def cdf(k, n, p): return sum(comb(n, i) * p**i * (1-p)**(n-i) for i in range(k+1))
def solve(f):
    lo, hi = 0.0, 1.0
    for _ in range(60):
        m = (lo+hi)/2
        lo, hi = (m, hi) if f(m) else (lo, m)
    return lo
for k, n in ((5,200),(7,200),(6,40),(7,40),(4,65),(12,73),(46,900)):
    low = solve(lambda p: 1-cdf(k-1, n, p) < 0.025); up = solve(lambda p: cdf(k, n, p) > 0.025)
    print(k, n, f"{100*k/n:.1f} %  95 % interval {100*low:.1f}-{100*up:.1f} %")
