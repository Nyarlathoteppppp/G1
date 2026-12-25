import sys,collections,numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from rd import *
from realtime.sensors.grandtour import GrandTourMission
for name in ('HAUS-1','ETH-2'):
    E=GrandTourMission(S+'missions/'+MISS[name][0]).T_imu_lidar
    for lab,X in (('identity',np.eye(4)),('E',E),('inv(E)',np.linalg.inv(E))):
        M=Mission(name,False); M.T=M.T@X; M.RV=rotvec(np.einsum('nji,njk->nik',M.T[:-1,:3,:3],M.T[1:,:3,:3])); cells=collections.Counter(); n=0
        for i,T,w in M.scans(step=9,rmax=5.0):
            h=w[:,2]-T[2,3]; s=(h>-0.6)&(h<0.3); n+=s.sum(); cells.update(map(tuple,np.unique(np.floor(w[s]/0.04).astype(int),axis=0)))
        print(name,lab,'points',n,'occupied 4 cm voxels',len(cells))
