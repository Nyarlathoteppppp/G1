import sys, numpy as np, time
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import camera_motion, core_camera, scaled
from scipy.spatial.transform import Rotation as Ro
from pathlib import Path
from dataclasses import replace
import cv2
from concurrent.futures import ThreadPoolExecutor
C=Path('/home/user/work/calibration/cache')
M=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23')
def lio_all(stop):
    cfg=make_config(M,[]); cfg.history_seconds=1e4; lio=_core.Lio(cfg); imu=M.imu(); k=0; S=[]
    for s in M.scans(0,stop):
        j=np.searchsorted(imu[:,0],s.t_end+.006); lio.add_imu_batch(imu[k:j]); k=j
        r=lio.process(s.t0,s.t_end,s.xyz,s.rel_time)
        if r.just_levelled: S.clear()
        T=r.T_world_imu
        if r.levelled: S.append((r.t,(lio.last_points_imu()@T[:3,:3].T+T[:3,3]).astype(np.float32)))
    return lio,S
def images(cam,scale):
    c0=M.camera(cam); c=scaled(c0,scale); st=M.image_stamps(cam); n=min(1500,len(st)); f=C/f'{cam}_{scale}.npy'
    if not f.exists():
        out=np.lib.format.open_memmap(str(f)+'.tmp',mode='w+',dtype=np.uint8,shape=(n,c.height,c.width,3))
        def L(i): out[i]=cv2.resize(M.image(cam,i,c0).image,(c.width,c.height),interpolation=cv2.INTER_AREA)
        with ThreadPoolExecutor(2) as ex: list(ex.map(L,range(n)))
        out.flush(); Path(str(f)+'.tmp').rename(f)
    return c,st[:n],np.load(f,mmap_mode='r')
if __name__=='__main__':
    t=time.time()
    for c in ('hdr_front','alphasense_front_center'): print(images(c,.5)[2].shape,time.time()-t,flush=True)
