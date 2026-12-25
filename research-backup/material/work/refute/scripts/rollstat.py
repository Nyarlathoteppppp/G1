# share of frames whose tilt exceeds 2 deg on the public G1 recordings: forward-axis pitch as localization_tf.py uses it
import sys,numpy as np
for f in sys.argv[1:]:
    z=np.load(f); T=z['T']; s=z['stats']; print(f,T.shape)
    # IMU frame of the inverted MID-360 -> level body at rest: use the median attitude as reference, remove yaw
    R=T[:,:3,:3]; up=R[:,2,:]              # world up in sensor axes
    u0=np.median(up,0); u0/=np.linalg.norm(u0)
    x=np.array([1.,0,0]); x-=u0*(x@u0); x/=np.linalg.norm(x); y=np.cross(u0,x)
    p=np.degrees(np.arcsin(np.clip(-(up@x),-1,1))); r=np.degrees(np.arcsin(np.clip(up@y,-1,1)))
    print(' pitch |.| p50 %.2f p95 %.2f max %.2f  share>2deg %.1f%% ; roll p95 %.2f share>2deg %.1f%%; tilt>2deg %.1f%%'%(*np.percentile(abs(p),[50,95]),abs(p).max(),100*np.mean(abs(p)>2),np.percentile(abs(r),95),100*np.mean(abs(r)>2),100*np.mean(np.hypot(p,r)>2)))
