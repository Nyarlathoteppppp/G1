import numpy as np, sys
z=np.load("/home/user/work/lingbot_local/openloop.npz"); rng=np.random.default_rng(0)
ci=lambda x: np.percentile([rng.choice(x,len(x)).mean() for _ in range(4000)],[2.5,97.5]).round(3)
print(list(z))
b0,b1=z["0.0_real"],z["0.0_black"]
for o in (0.5,-0.5,1.0,-1.0):
    r,b=z[f"{o}_real"],z[f"{o}_black"]; s=np.sign(o)
    a=s*(r[:,3]-b0[:,3]); c=s*(b[:,3]-b1[:,3])       # sideways response relative to the unshifted route
    hit=r[:,5]<0.3
    print(o,"response real %.3f %s black %.3f %s"%(a.mean(),ci(a),c.mean(),ci(c)),"paired black-real",(c-a).mean().round(3),ci(c-a),"| blocked n",hit.sum(),"real",(c-a)[hit].mean().round(3),ci((c-a)[hit]),"free",(c-a)[~hit].mean().round(3),ci((c-a)[~hit]))
R=np.concatenate([z[f"{o}_real"] for o in (0.5,-0.5,1.0,-1.0)]);B=np.concatenate([z[f"{o}_black"] for o in (0.5,-0.5,1.0,-1.0)])
h=R[:,5]<0.3; x,y=R[h,6]<0.3,B[h,6]<0.3
print("all shifted: route blocked",h.sum(),"predicted blocked real",x.mean().round(3),"black",y.mean().round(3),"real better",(y&~x).sum(),"black better",(x&~y).sum())
f=~h; print("route free",f.sum(),"pred blocked real",(R[f,6]<0.3).mean().round(3),"black",(B[f,6]<0.3).mean().round(3))
