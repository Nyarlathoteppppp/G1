import sys, json, numpy as np
W="/home/user/work/g1_adapter_review/run/"; n=sys.argv[1]
b=json.load(open(W+n+".bench.json")); m=json.load(open(W+n+".mock.json"))
def q(x,name,s=1e3):
    x=np.array(x)*s; print(f"{name:34s} n={len(x):5d} p50={np.percentile(x,50):7.2f} p95={np.percentile(x,95):7.2f} p99={np.percentile(x,99):7.2f} max={x.max():7.2f} min={x.min():7.2f}")
off=lambda st: st-m["clock_offset"]
true=lambda st: (st-m["clock_offset"])/(1+m["drift"])
print("load",b["load"],"mock late max ms",round(m["late_ms_max"],1),"ring lost",b["lost"],"robot msgs",b["robot"])
for k in ("imu","scan"):
    pub=np.array(m["published"][k]); r=np.array([[x[0],x[1] if k=="imu" else x[2],x[2] if k=="imu" else x[3]] for x in b[k]])
    r[:,0]+=0.0087; tt=true(pub[:,0]); i=np.clip(np.searchsorted(tt,r[:,0]),1,len(tt)-1)
    i=np.where(np.abs(tt[i-1]-r[:,0])<np.abs(tt[i]-r[:,0]),i-1,i)
    span=(pub[:,1]>r[0,1]-.001)&(pub[:,1]<r[-1,1]+.0)
    # match by order to be exact: published within the received window
    print(k,"rate out",round((len(r)-1)/(r[-1,1]-r[0,1]),2),"Hz; published in window",int(span.sum()),"received",len(r))
    first=np.argmin(np.abs(pub[:,1]-r[0,1])); 
    j=np.array([np.searchsorted(pub[:,1],a,"right")-1 for a in r[:,1]])
    q(r[:,1]-pub[j,1],k+" publish->callback"); q(r[:,2]-r[:,1],k+" callback->ring reader"); q(r[:,2]-pub[j,1],k+" publish->ring reader")
    q(r[:,0]-tt[i],k+" host time error (nearest)")
    if k=="imu": dt=np.diff(r[:,0]); q(dt,"imu dt"); 
    else:
        I=np.array(b["imu"]); 
rel=[]
# relative error scan t0 vs imu mapping: mapping offset difference
I=np.array(b["imu"]); pi=np.array(m["published"]["imu"]); ps=np.array(m["published"]["scan"])
def dev(host,pub):
    host=host+0.00849; tt=true(pub[:,0]); i=np.clip(np.searchsorted(tt,host),1,len(tt)-1); return np.where(np.abs(tt[i-1]-host)<np.abs(tt[i]-host),i-1,i)
t0s=b["scan"][5]; st0=ps[dev(np.array([t0s[0]]),ps)[0],0]; ref=t0s[0]-st0
i0=np.argmin(np.abs(pi[:,0]-(I[0,0]-ref))); oi=I[:,0]-pi[i0:i0+len(I),0]
for s in b["scan"]:
    st=ps[np.argmin(np.abs(ps[:,0]-(s[0]-ref))),0]; a=(I[:,0]>=s[0])&(I[:,0]<=s[1])
    if a.any(): rel.append(np.abs((s[0]-st)-oi[a]).max())
q(rel,"scan vs imu relative time error",1e6)
R=np.array(m["received"]); c=np.array(b["cmd"])
if len(R):
    lat=[]; 
    for t,v in c:
        k=np.where((np.abs(R[:,1]-v)<1e-7)&(R[:,0]>=t)&(R[:,0]<t+1))[0]
        if len(k): lat.append(R[k[0],0]-t)
    if lat: q(lat,"command release->robot handler")
    dt=np.diff(R[:,0]); q(dt,"command period at robot")
    print("last nonzero", R[np.abs(R[:,1:4]).sum(1)>0][-1,0]-m["start"],"last 4:",np.round(R[-4:,1:],3).tolist(),"durations",set(R[:,4]))
