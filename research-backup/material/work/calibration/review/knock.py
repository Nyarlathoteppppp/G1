import sys; sys.path.insert(0,'/home/user/G1')
from pathlib import Path
from realtime.benchmarks.calibration_grandtour import *
cam=sys.argv[1]
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
data,im=load(m,102),load_images(m,cam,0.5,1500,Path('/home/user/work/calibration/cache'))
for name,k in (('4deg',injection(4)),('8deg',injection(8)),('80ms',injection(ms=80)),('none',np.zeros(8)),('2deg',injection(2)),('1deg',injection(1)),('0.5deg',injection(.5))):
    r=stream(data,im,40,100,np.zeros(8),70.0 if name!='none' else None,k)
    h=r['history']; seq=[]
    for x in h:
        if not seq or seq[-1][1]!=x['health']: seq.append((x['t'],x['health'],x['level']))
    print(cam,name,'changes',r['changes'],'rej',r['rejected'],'final',[x for x in r['final']['error'][:7]],'ms',r['ms_p50_p95_p99_max'],r['load']); print('    ',seq[:14],flush=True)
