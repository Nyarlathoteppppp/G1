"""SYNTHETIC Monte Carlo. Featureless corridor along x (walls y=+-1.2, floor/ceiling), point-to-plane Hessian in x.
Q: Hatleskog & Alexis (2410.10784) assume independent normal noise per correspondence. In a surfel map all points of one cell share one noisy normal.
How much does that change (a) mean, (b) spread of the noise-induced H_xx, (c) their non-degeneracy probability p_u (s=10)?"""
import numpy as np
from math import erf,sqrt
rng=np.random.default_rng(0); N=2600; sn=np.radians(1.5); w=1/0.02**2
def trial(M):
    # M surfels; each point picks one. normals n = e_y or e_z tilted by eta; x component of the tilt is what creates H_xx.
    eta=rng.normal(0,sn,M); idx=rng.integers(0,M,N); return w*np.sum(eta[idx]**2)
mu=w*N*sn**2; var_ind=2*N*(w*sn**2)**2
print(f'N={N}, normal sigma 1.5 deg, predicted mean H_xx {mu:.0f}, independent-theory std {sqrt(var_ind):.0f}')
for M in (100000,800,200,50,12):
    h=np.array([trial(M) for _ in range(4000)])
    # signal a true information a = f*mu ; p_u = P(ahat >= 11 xi) with xi~N(mu,var)
    pu=lambda f,s:0.5*(1+erf(((1+f)*mu/11-mu)/(s*sqrt(2))))
    row={f:(round(pu(f,sqrt(var_ind)),3),round(pu(f,h.std()),3)) for f in (0,5,9,10,11,15)}
    print(f'surfels {M:6d}: mean/pred {h.mean()/mu:.3f}, std/independent-theory {h.std()/sqrt(var_ind):.1f}, std/mean {h.std()/mu:.3f}; p_u (theory std, true std) at true info f*mean: {row}')
