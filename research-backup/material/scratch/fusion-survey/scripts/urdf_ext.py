import sys, glob, os
import xml.etree.ElementTree as ET
import numpy as np
def rpy(r,p,y):
    cr,sr=np.cos(r),np.sin(r);cp,sp=np.cos(p),np.sin(p);cy,sy=np.cos(y),np.sin(y)
    Rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]]);Ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]);Rz=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    return Rz@Ry@Rx
np.set_printoptions(precision=6,suppress=True)
seen={}
for f in sorted(sum([glob.glob(g) for g in sys.argv[1:]],[])):
    try: r=ET.parse(f).getroot()
    except Exception as e: print(f,e); continue
    J={}
    for j in r.findall('joint'):
        o=j.find('origin'); xyz=[float(v) for v in (o.get('xyz','0 0 0') if o is not None else '0 0 0').split()]
        rp=[float(v) for v in (o.get('rpy','0 0 0') if o is not None else '0 0 0').split()]
        J[j.find('child').get('link')]=(j.get('name'),j.get('type'),j.find('parent').get('link'),xyz,rp)
    out=[]
    for l in ('mid360_link','d435_link','imu_in_torso','head_link','torso_link'):
        if l in J: out.append((l,)+J[l])
    key=repr(out)
    if key in seen: seen[key].append(os.path.basename(f)); continue
    seen[key]=[os.path.basename(f)]
for k,v in seen.items():
    print('FILES',len(v),v)
    for t in eval(k): print('   ',t)
