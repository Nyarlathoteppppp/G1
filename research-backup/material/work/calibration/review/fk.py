import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, glob, os, re
from realtime.calibration.kinematics import *
from realtime.localization.leg_odometry import torso_in_pelvis
D='/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description/'
rng=np.random.default_rng(3)
for f in sorted(glob.glob(D+'*.urdf')):
    try: m=UrdfModel.from_file(f)
    except Exception as e: print(os.path.basename(f),'ERR',e); continue
    if 'torso_link' not in m.links: print(os.path.basename(f),'no torso'); continue
    mv=m.moving_joints('pelvis','torso_link'); y,r,p=rng.uniform(-.4,.4,3)
    q={j:{'waist_yaw_joint':y,'waist_roll_joint':r,'waist_pitch_joint':p}.get(j,0) for j in mv}
    a=(y if 'waist_yaw_joint' in mv else 0, r if 'waist_roll_joint' in mv else 0, p if 'waist_pitch_joint' in mv else 0)
    e=np.abs(m.transform('pelvis','torso_link',q)-torso_from_waist(*a)).max(); e2=np.abs(torso_in_pelvis(*a)-torso_from_waist(*a)).max()
    L=[l for l in m.links if 'mid360' in l or 'd435' in l]
    print(os.path.basename(f),mv,'err %.2g legodo %.2g'%(e,e2),{l:m.moving_joints('torso_link',l) for l in L}, m.transform('pelvis','torso_link',{j:0 for j in mv})[:3,3])
