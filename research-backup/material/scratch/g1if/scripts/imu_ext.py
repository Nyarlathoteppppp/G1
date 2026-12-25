import math
def mul(A,B): return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def app(R,v): return [sum(R[i][k]*v[k] for k in range(3)) for i in range(3)]
def rpy(r,p,y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return mul([[cy,-sy,0],[sy,cy,0],[0,0,1]],mul([[cp,0,sp],[0,1,0],[-sp,0,cp]],[[1,0,0],[0,cr,-sr],[0,sr,cr]]))
R=rpy(math.pi,0.05112069379091391,0); t=[0.0002835,0.00003,0.428434]; o=[0.011,0.02329,-0.04412]      # IMU origin in lidar frame, no rotation
p=[a+b for a,b in zip(app(R,o),t)]; print("T_torso_midimu t =",[round(v,6) for v in p])
ti=[-0.03959,-0.00224,0.14792]; d=[a-b for a,b in zip(p,ti)]; print("T_imu_in_torso_midimu t =",[round(v,6) for v in d],"|t| = %.3f"%math.sqrt(sum(v*v for v in d)))
g=app([[R[j][i] for j in range(3)] for i in range(3)],[0,0,9.80665]); print("static upright: accelerometer of the MID-360 IMU should read",[round(v,3) for v in g],"m/s^2 =",[round(v/9.80665,4) for v in g],"g")
