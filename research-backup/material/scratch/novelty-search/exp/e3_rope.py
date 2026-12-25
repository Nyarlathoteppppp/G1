"""REAL public data: GrandTour HAUS-1 (2024-11-11-16-14-23), ANYmal quadruped, inverted MID-360, museum rope barriers ~0.55 m high (checked in camera images). NOT a G1.
Final version: correct extrinsic, per-point deskew, true ray origins. rope = elevated thin points; control = solid structure at the same height."""
import sys, numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from rd import *
from scipy.special import betaln
from scipy.optimize import minimize
H=0.924; M=Mission('HAUS-1'); C=0.10; N=700; cb=np.zeros((N,N),np.int32); low=cb.copy(); ctl=cb.copy(); sz=np.zeros((N*N,3)); sq=np.zeros(N*N); nz=np.zeros(N*N); O=None
for i,T,w in M.scans(rmax=6.0,step=2):
    if O is None: O=T[:2,3]-35
    h=w[:,2]-T[2,3]+H; q=np.floor((w[:,:2]-O)/C).astype(int); m=((q>=1)&(q<N-1)).all(1)&(h>0.12)&(h<0.64); k=q[m,0]*N+q[m,1]; h=h[m]; w=w[m]; s=h>0.48; a=np.unique(k[s]); b=np.unique(k[h<0.42])
    cb.ravel()[a]+=1; low.ravel()[b]+=1; np.add.at(sz,k[s],w[s]); np.add.at(sq,k[s],w[s,2]**2); np.add.at(nz,k[s],1); ctl.ravel()[np.intersect1d(a,b)]+=1
L3=sum(np.roll(np.roll(low,a,0),b,1) for a in (-1,0,1) for b in (-1,0,1)); id=np.flatnonzero(((cb>=4)&(L3==0)).ravel()); mu=sz[id]/nz[id,None]; sd=np.sqrt(np.maximum(0,sq[id]/nz[id]-mu[:,2]**2)); Xr=mu[sd<0.03][::3]
ic=np.flatnonzero((ctl>=8).ravel()); Xc=(sz[ic]/nz[ic,None])[::10]; np.savez('e3_refs.npz',rope=Xr,control=Xc); print('elevated cells',len(id),'thin (z std<3 cm)',(sd<0.03).sum(),'rope points used',len(Xr),'control points',len(Xc),'median height above ground of rope points?',np.round(np.median(Xr[:,2]),2))
R0=[]; 
rec={'rope':[],'control':[]}
for i,T,w,o in M.scans(origins=True):
    d=w-o; L=np.linalg.norm(d,axis=1); u=d/L[:,None]; el=np.degrees(np.arcsin(np.clip(u[:,2],-1,1))); s=(el>-35)&(el<-2); u=u[s];L=L[s];oo=o[s]; ou=(oo*u).sum(1); o2=(oo**2).sum(1)
    for lab,X in (('rope',Xr),('control',Xc)):
        R=np.linalg.norm(X-T[:3,3],axis=1); v=np.flatnonzero((R>0.9)&(R<4.0))
        if len(v)==0: continue
        sp=X[v]@u.T-ou[None]; D2=(X[v]**2).sum(1)[:,None]-2*X[v]@oo.T+o2[None]; near=(sp>0)&(D2-sp**2<0.05**2); dr=L[None]-sp; h10=(near&(np.abs(dr)<=0.10)).sum(1); p10=(near&(dr>0.15)).sum(1); r15=(D2-2*sp*L[None]+L[None]**2<0.15**2).sum(1); g=(h10+p10+r15)>0
        rec[lab].append(np.c_[v[g],np.full(g.sum(),i),R[v][g],h10[g],p10[g],r15[g]])
rec={k:np.concatenate(x) for k,x in rec.items()}; np.savez('e3_rec.npz',**rec); b=np.array([1.0,1.5,2.0,2.5,3.0,3.5,4.0]); bins=[f'{x:.1f}-{y:.1f}' for x,y in zip(b[:-1],b[1:])]
def segs(r):
    for v in np.unique(r[:,0]):
        x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]
        for s in np.split(x,np.flatnonzero(np.diff(x[:,1])>30)+1): yield v,s
tab={}
for lab,r in rec.items():
    print(f'===== {lab}: per-scan rows {len(r)}'); bf=[]; W={5:[],10:[],20:[]}
    for v,s in segs(r):
        f=np.flatnonzero(s[:,5]>0); 
        if len(f): bf.append(s[:f[0]+1,4].sum())
        for win in W:
            w=((s[:,1]-s[0,1])//win).astype(int)
            for k in np.unique(w):
                y=s[w==k]
                if len(y)>=0.6*win: W[win].append((y[:,2].mean(),y[:,5].sum(),y[:,3].sum(),(y[:,3]+y[:,4]).sum(),v,y[0,1]))
    print('(a) rays that passed through before the first return within 15 cm, 25/50/75/90%:',np.percentile(bf,[25,50,75,90]).round(0)); tab[lab]=np.array(W[10],float)
    for win in W: w=np.array(W[win],float); print(f'(b) dwell {win/10:.1f} s: P(no return within 15 cm) by range',{k:round(float((w[(w[:,0]>=x)&(w[:,0]<y),1]==0).mean()),2) for k,x,y in zip(bins,b[:-1],b[1:])})
    pw=[(tab[lab][(tab[lab][:,0]>=x)&(tab[lab][:,0]<x+0.5),1]==0).mean() for x in b[:-1]]; F={1:[],2:[],3:[]}; sp=[]; pr=[]; ids=set()
    for v,s in segs(r):
        j=int(np.argmin(s[:,2]))
        if s[j,2]>1.6: continue
        far=np.flatnonzero(s[:j+1,2]>=3.4)
        if len(far)==0: continue
        a=s[far[-1]:j+1]; c=np.cumsum(a[:,5]); sp.append((a[0,2]-a[-1,2])/max(0.1*(a[-1,1]-a[0,1]),0.1)); ids.add(v)
        for k in F: f=np.flatnonzero(c>=k); F[k].append(a[f[0],2] if len(f) else 0.0)
        q=[]
        for Rm in (2.5,2.0,1.5):
            y=a[a[:,2]>=Rm]; p=1.0
            if len(y):
                w=((y[:,1]-a[0,1])//10).astype(int)
                for k in np.unique(w): p*=np.interp(y[w==k,2].mean(),b[:-1]+0.25,pw)**min(1,(w==k).sum()/10)
            q.append(p)
        pr.append(q)
    pr=np.array(pr); print(f'(c) approaches {len(sp)} ({len(ids)} points), closing speed 25/50/75% {np.percentile(sp,[25,50,75]).round(2)} m/s')
    for k in F: print(f'    range at which {k} return(s) accumulated, 10/25/50/75/90%:',np.percentile(F[k],[10,25,50,75,90]).round(2))
    for n,Rm in enumerate((2.5,2.0,1.5)): print(f'    no return yet at {Rm} m: observed {(np.array(F[1])<Rm).mean():.2f}, if 1 s windows were independent {pr[:,n].mean():.3f}; fewer than 3 returns: {(np.array(F[3])<Rm).mean():.2f}')
W=tab['rope']; tr=(W[:,5]//200).astype(int)%2==0; nll=lambda t,k,n: -(betaln(k+np.exp(t[0]),n-k+np.exp(t[1]))-betaln(*np.exp(t))).sum(); pi=np.zeros(len(W)); pb=pi.copy(); par=[]
for x,y in zip(b[:-1],b[1:]):
    m=(W[:,0]>=x)&(W[:,0]<y)&(W[:,3]>0); a=m&tr; k,n=W[a,2],W[a,3]; q=k.sum()/n.sum(); f=min((minimize(nll,z,args=(k,n),method='Nelder-Mead') for z in ([-1.,1.],[-3.,-1.],[0.,2.])),key=lambda z:z.fun); A,B=np.exp(f.x); par.append((float(x),round(q,3),round(A,3),round(B,3),round(1/(A+B+1),2))); pi[m]=(1-q)**W[m,3]; pb[m]=np.exp(betaln(A,B+W[m,3])-betaln(A,B))
te=~tr&(W[:,3]>0)&(W[:,0]>=1)&(W[:,0]<4); z0=W[:,2]==0; print('(d) 10 cm voxel, 1 s windows; fit on even 20 s blocks, test on odd ones. range, q, a, b, rho:',par,' test windows',te.sum())
for x,y in ((3,6),(6,12),(12,25),(25,50),(50,9999)):
    m=te&(W[:,3]>=x)&(W[:,3]<y); 
    if m.sum()>30: print(f'    crossing rays {x}-{y-1}: n={m.sum()} P(no hit) observed {z0[m].mean():.2f} | independent rays {pi[m].mean():.3f} | beta-binomial {pb[m].mean():.2f}')
S_=[]
for v in np.unique(rec['rope'][:,0]):
    x=rec['rope'][rec['rope'][:,0]==v]; x=x[np.argsort(x[:,1])]; x=x[(x[:,3]+x[:,4])>0]; l=0; occ=[]; seen=False
    for row in x: l=min(3.5,l+0.85) if row[3]>0 else max(-2.0,l-0.4); seen|=row[3]>0; occ.append((row[2],l>0,seen))
    if occ: o=np.array(occ,float); S_.append((o[-1,1],o[o[:,0]<1.5,1].mean() if (o[:,0]<1.5).any() else np.nan,seen,o[:,1].max()))
S_=np.array(S_,float); print(f'(e) standard log-odds (+0.85/-0.40, clamp -2..3.5) on the rope voxel: ever hit {S_[:,2].mean():.2f}, ever occupied {S_[:,3].mean():.2f}, occupied at the end {S_[:,0].mean():.2f}, share of time occupied when <1.5 m away {np.nanmean(S_[:,1]):.2f}')
for lab in rec:
    for Th in (0.4,1.0,2.0,5.0):
        res=[]
        for v in np.unique(rec[lab][:,0]): x=rec[lab][rec[lab][:,0]==v]; x=x[np.argsort(x[:,1])]; c=np.r_[0,np.cumsum(x[:,5])]; j=np.searchsorted(x[:,1],x[:,1]-Th*10+1e-6); res.append(np.c_[x[:,2],(c[1:]-c[j])>=2])
        res=np.concatenate(res); print(f'(f) {lab}: >=2 returns within the last {Th} s, share of time true:',{k:round(float(res[(res[:,0]>=x)&(res[:,0]<y),1].mean()),2) for k,x,y in zip(bins,b[:-1],b[1:])})
