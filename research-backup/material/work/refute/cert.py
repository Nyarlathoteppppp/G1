import numpy as np
tr,a,m=.35,.8,.12
vs=lambda R,A,m=m: a*(np.sqrt((A+tr)**2+2*(R-m)/a)-(A+tr))
Ad=lambda R,v=.5: (R-m-v*v/2/a)/v-tr
for R in(1.5,3,5): print(R,[round(vs(R,A),2) for A in(.35,.7,1.64,3,6)],round(Ad(R),1))
vf=lambda c,u,tf=.19: a*(np.sqrt((tr+u/a)**2+2*(c-m-u*(tf+tr))/a)-(tr+u/a))
for u in(0,1,1.4): print(u,[round(vf(c,u),2) for c in(1,1.5,2,3)])
print('neff',50/(1+49*.56),'stop dist .5',.5*tr+.25/2/a+m)
