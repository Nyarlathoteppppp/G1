import json,re,numpy as np
D={r['key']:r for r in map(json.loads,open('/home/user/work/calibration/results.jsonl'))}
for c in ('hdr_front','alphasense_front_center'):
    a,b,ra,rb=[],[],[],[]
    for l in open('/home/user/work/calibration/review/imu.log'):
        m=re.match(r'0.0087 (\S+) (\d+) \[(.*)\] res (\S+)',l)
        if m and m[1]==c:
            r=D[f'repeat/{c}/{m[2]}/0']; b.append([float(x) for x in m[3].split(',')]); a.append(r['error'][:7]); ra.append(r['residual']); rb.append(float(m[4]))
    a,b=np.array(a),np.array(b); print(c,'t old',a[:,6],a[:,6].mean().round(2),'t new',b[:,6],b[:,6].mean().round(2),'|rot| old',np.linalg.norm(a[:,:3],axis=1).mean().round(3),'new',np.linalg.norm(b[:,:3],axis=1).mean().round(3),'|x|',np.abs(a[:,3]).mean().round(2),np.abs(b[:,3]).mean().round(2),'|z|',np.abs(a[:,5]).mean().round(2),np.abs(b[:,5]).mean().round(2),'res',ra,rb)
