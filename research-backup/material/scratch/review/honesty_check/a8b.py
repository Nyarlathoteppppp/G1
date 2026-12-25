import json, glob, numpy as np
S="/tmp/claude-0/s/952302915169/scratchpad/review/honesty/relo_new/"
tot={}
for f in sorted(glob.glob(S+"score_*.json")):
    g=json.load(open(f)); name=f.split("/")[-1]
    c=dict(plain=(sum(r["plain"] is True for r in g),sum(r["plain"] is False for r in g)),checked=(sum(r["checked"] is True for r in g),sum(r["checked"] is False for r in g)),
           walk=(sum(bool(r["answer"] and r["answer"][0]) for r in g),sum(bool(r["answer"] and not r["answer"][0]) for r in g),sum(r["answer"] is None for r in g)))
    print(name,len(g),c)
    k="changed" if "changed" in name else "plain"
    t=tot.setdefault(k,np.zeros(7,int)); t+=np.array([*c["plain"],*c["checked"],*c["walk"]])
print(tot)
a=np.load(S+"places.npz")["T"][:,:3,3]; b=np.load("/tmp/claude-0/s/952302915169/scratchpad/relo2/places.npz")["T"][:,:3,3]
d=np.linalg.norm(a[:,None]-b[None],axis=2).min(1); print("new places",len(a),"distance to the nearest old place: min/median",d.min().round(3),np.median(d).round(2),"identical",int((d<0.01).sum()))
# exact upper limits for zero errors
print("95 % upper limit of the error share for 0 of 298:",round(1-0.05**(1/298),4),"0 of 675:",round(1-0.05**(1/675),4))
