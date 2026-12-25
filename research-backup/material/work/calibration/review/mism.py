import sys; sys.path.insert(0,'/home/user/G1')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
cam=sys.argv[1]
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
data,im=load(m,102),load_images(m,cam,0.5,1500,Path('/home/user/work/calibration/cache'))
ref=CameraCalibration.of(im.cam); G={}
for name,d in (('0',np.zeros(8)),('0.5',injection(.5)),('1',injection(1)),('2',injection(2)),('4',injection(4)),('8',injection(8)),('80ms',injection(ms=80)),('30cm',injection(cm=30))):
    pc=keyframes(data,im,40,100,0.5); pc.drop_before(0); c=ref.plus(d)
    # link like the tracker: partners within 25 s
    pc.link(c)
    kf=pc.keyframes; val=[]
    for i,k in enumerate(kf):
        q=[]
        for j in k.partners:
            if kf[i].t-kf[j].t>25: continue
            for a,b in ((i,j),(j,i)):
                e=pc.residuals(a,b,c,1,False)
                if e is not None and len(e[0])>=80:
                    from realtime.calibration.pairs import spread
                    q.append(max(.02,spread(e[0]))/max(e[3],1e-6))
        if q: val.append((kf[i].t-data.base-40,np.median(q)))
    v=np.array(val); run=np.array([np.median(v[max(0,n-11):n+1,1]) for n in range(11,len(v))]); G[name]=run
    print(cam,name,len(v),'per kf p5/50/95',np.round(np.percentile(v[:,1],[5,50,95]),3),'12-kf median: min/med/max',np.round([run.min(),np.median(run),run.max()],3),flush=True)
