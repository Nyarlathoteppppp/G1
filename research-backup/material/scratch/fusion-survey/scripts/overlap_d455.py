import sys,numpy as np
sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/scripts')
def ov(R,t,W,H,fx,fy,cx,cy,r=3.0):
    az=np.deg2rad(np.arange(-180,180,0.5));el=np.deg2rad(np.arange(-7,52,0.5));A,E=np.meshgrid(az,el);w=np.cos(E)
    P=np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],-1)*r;C=P@R.T+t;z=C[...,2];s=np.where(z>0,z,1)
    u=fx*C[...,0]/s+cx;v=fy*C[...,1]/s+cy;m=(z>0.1)&(u>=0)&(u<W)&(v>=0)&(v<H);return (w*m).sum()/w.sum()
# inverted LiDAR frame: x fwd, y right, z down. Camera optical z=fwd pitched down by p (relative to LiDAR plane)
for p in (0,8.4,15,22,30):
    a=np.deg2rad(p);R=np.array([[0,1,0],[-np.sin(a),0,np.cos(a)],[np.cos(a),0,np.sin(a)]]);t=np.array([0,-.09,-.15])
    print('D455 1280x720 pitch %4.1f deg down rel. LiDAR plane: %.1f%% of LiDAR solid angle ; D435 colour 1280x720: %.1f%%'%(p,100*ov(R,t,1280,720,623.9,623.5,655.1,355.7),100*ov(R,t,1280,720,910,910,640,365)))
