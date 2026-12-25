import sys,os,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import rosbag1 as rb
np.set_printoptions(precision=4,suppress=True,linewidth=170)
D='/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/data/hr2kilo/'
for name in ('spin.bag','run.bag'):
    z=np.load(D+name+'.npz');I=z['I'];t=I[:,0];a=I[:,5:8];w=I[:,2:5]
    print('=====',name)
    sat=(np.abs(a)>3.99)
    any_=sat.any(1);idx=np.flatnonzero(any_);ev=np.split(idx,np.flatnonzero(np.diff(idx)>4)+1)
    L=[len(e) for e in ev];print('saturated samples',any_.sum(),'of',len(t),'%.3f%%'%(100*any_.mean()),'events',len(ev),'len hist',np.bincount(L),'events/s %.2f'%(len(ev)/(t[-1]-t[0])))
    mv=np.linalg.norm(w,axis=1)
    # IMU stamp jitter: residual to linear clock fit
    k=np.arange(len(t));p=np.polyfit(k,t-t[0],1);res=(t-t[0]-np.polyval(p,k))*1e3
    print('IMU mean period ms %.6f  stamp jitter rms ms %.3f  p1/p99 %.3f %.3f max|.| %.3f'%(p[0]*1e3,res.std(),*np.percentile(res,[1,99]),np.abs(res).max()))
    # detrended slow drift vs fast jitter
    sm=np.convolve(res,np.ones(401)/401,'valid');r2=res[200:-200]-sm;print('  after 2 s moving mean: rms %.3f ms max %.3f'%(r2.std(),np.abs(r2).max()))
    dtq=np.round(np.diff(t)*1e3,2);v,c=np.unique(dtq,return_counts=True);o=np.argsort(c)[::-1][:8];print('  dt modes ms',list(zip(v[o],c[o])))
    # packets
    n=0;gaps=[];body=[];tagzero={};adhR=[];norR=[]
    from collections import Counter
    TZ=Counter();TN=Counter()
    for tp,ty,tr,b in rb.read(D+name,topics={'/livox/lidar'}):
        ts,tb,P=rb.livox_custom(b);n+=1
        o=P['offset_time'].astype('i8');
        if len(o)%96==0:
            s=o.reshape(-1,96)[:,0]; gaps.append(np.diff(s)/1e3)
        r=np.sqrt(P['x'].astype('f8')**2+P['y'].astype('f8')**2+P['z'].astype('f8')**2)
        z0=r<1e-6;TZ.update(P['tag'][z0].tolist());TN.update(P['tag'][~z0].tolist())
        m=(r>0.05)&(r<0.5)
        if n%4==0: body.append(np.c_[P['x'][m],P['y'][m],P['z'][m]])
    g=np.concatenate(gaps);print('packet start interval us: median %.1f p1 %.1f p99 %.1f min %.1f max %.1f  negative %.3f'%(np.median(g),*np.percentile(g,[1,99]),g.min(),g.max(),(g<0).mean()))
    print('tags on no-return points',{hex(k):v for k,v in TZ.most_common(5)});tot=sum(TN.values());print('tags on valid points',{hex(k):round(v/tot,5) for k,v in TN.most_common(10)});print('adhesion share of valid pts %.4f'%(sum(v for k,v in TN.items() if k&3)/tot))
    B=np.concatenate(body);R=np.linalg.norm(B,axis=1);az=np.degrees(np.arctan2(B[:,1],B[:,0]));el=np.degrees(np.arcsin(B[:,2]/R))
    print('near points: range p1/50/99',np.percentile(R,[1,50,99]),' el p1/50/99',np.percentile(el,[1,50,99]));h,e=np.histogram(az,np.arange(-180,181,30));print('  azimuth hist (30deg bins from -180)',(h/len(az)).round(3))
