"""Pure arithmetic + SYNTHETIC Monte Carlo (point obstacles on a line, no robot dynamics beyond v, a_brake). Checks the two-age speed law.
Fast layer (LiDAR map, age tf): v_f = max v s.t. v*tr + v^2/2a + u*(tf+tr+v/a) + m <= c
Slow layer (model statement verified to range Rs from the pose at t0, peak age A): v_s = max v s.t. v*(A+tr) + v^2/2a + ms <= Rs"""
import numpy as np
def root(b,c,a): return a*(np.sqrt(np.maximum(0,b*b+2*np.maximum(0,c)/a))-b)
def vf(c,tf,tr=.35,a=.8,u=0.,m=.12): return root(tr+u/a, c-m-u*(tf+tr), a)
def vs(R,A,tr=.35,a=.8,m=.12): return root(A+tr, R-m, a)
print('fast layer, clear distance c, LiDAR age 0.19 s, tr 0.35 s, a 0.8 m/s^2, m 0.12 m')
for u in (0,.5,1.,1.4): print(f'  u={u}: ',{c:round(float(vf(c,.19,u=u)),2) for c in (1.,1.5,2.,3.,4.)})
print('slow-only hazards, verified range R; peak age A (s)')
for R in (1.5,2.5,3.,5.): print(f'  R={R}: ',{A:round(float(vs(R,A)),2) for A in (.35,.7,1.44,1.64,3.,6.,12.)})
for v in (.3,.5,.6): print(f'  crossover: a slow age limits a {v} m/s robot only above A = ',{R:round((R-.12-v*v/1.6)/v-.35,2) for R in (1.5,2.5,3.,5.)})
rng=np.random.default_rng(1); n=400000
# fast layer check: obstacle at range d in the direction of travel at observation time, approaches with speed <=u; sampled c is the clear distance measured with age tf
u=1.0; tf=rng.uniform(0,.3,n); tr=.35; a=.8; c=rng.uniform(.3,4,n); v=np.minimum(vf(c,tf,u=u,m=0),1.5); s=rng.uniform(0,1,n)*u; stop=v*tr+v*v/2/a; T=tr+v/a; gap=c-s*(tf+T)-stop; print('fast law: min gap at standstill over',n,'draws',round(float(gap[v>0].min()),4),'violations while moving',int((gap[v>0]<-1e-9).sum()))
print('  after standstill the same obstacle still reaches the robot within 3 s in',round(float((gap[v>0]<s[v>0]*3).mean()),2),'of draws (passive safety only)')
# slow law: constant v, updates with random latency/period, peak age <= A; hazard uniformly placed; robot reacts only to slow layer
A=1.64; R=3.; viol=0; N=20000
for v,name in ((float(vs(R,A,m=0)),'v_s'),(1.3*float(vs(R,A,m=0)),'1.3 v_s')):
    viol=0
    for _ in range(N):
        t0=rng.uniform(0,.3); hz=rng.uniform(R,R+6); t=t0; det=None                 # capture times
        while True:
            L=rng.uniform(.5,1.1); per=rng.uniform(0,A-1.1)                       # next capture `per` after result, so peak age = L_next + per + L_cur-ish <= bound below
            x=v*t
            if hz-x<=R: det=t+L; break
            t+=per
        x=v*(det+tr)+v*v/2/a; viol+=x>hz
    print(f'slow law, {name}={v:.2f} m/s: collisions {viol}/{N}')
