import numpy as np
# same camera as simframes.py VIEW["office"]
W_,H_=1200,600
eye,at,fov=map(np.asarray,((5.7,-11.2,12.6),(5.7,-0.55,-0.3),47))
f=W_/2/np.tan(np.radians(fov)/2)
def look_at(eye,at):
    z=at-eye; z=z/np.linalg.norm(z); x=np.cross(z,[0,0,1.]); x/=np.linalg.norm(x); y=np.cross(z,x)
    T=np.eye(4); T[:3,:3]=np.c_[x,y,z]; T[:3,3]=eye; return T
Ti=np.linalg.inv(look_at(eye.astype(float),at.astype(float)))
pr=lambda P: (lambda c: np.c_[f*c[:,0]/c[:,2]+W_/2, f*c[:,1]/c[:,2]+H_/2])(np.asarray(P,float)@Ti[:3,:3].T+Ti[:3,3])
print('path point behind the table on the floor (3.5,3.09,0.05):', pr([[3.5,3.09,0.05]]).round())
print('table top corners', pr([[2.3,1.9,0.75],[4.2,1.9,0.75],[2.3,2.8,0.75],[4.2,2.8,0.75]]).round())
