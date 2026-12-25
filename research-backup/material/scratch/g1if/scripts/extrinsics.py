"""T_mid360_d435 etc. from the official G1 URDF. stdlib only (python3 -I).  URDF rpy: R = Rz(y) Ry(p) Rx(r)."""
import sys, math, xml.etree.ElementTree as ET

def mm(A, B): return [[sum(A[i][k]*B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
def T(xyz, r): R = rpy(*r); return [R[i]+[xyz[i]] for i in range(3)]+[[0, 0, 0, 1]]
def inv(M):
    R = [[M[j][i] for j in range(3)] for i in range(3)]
    return [R[i]+[-sum(R[i][k]*M[k][3] for k in range(3))] for i in range(3)]+[[0, 0, 0, 1]]
def quat(M):  # xyzw
    m = M; tr = m[0][0]+m[1][1]+m[2][2]
    q = [0]*4
    w = math.sqrt(max(0, 1+tr))/2; x = math.sqrt(max(0, 1+m[0][0]-m[1][1]-m[2][2]))/2
    y = math.sqrt(max(0, 1-m[0][0]+m[1][1]-m[2][2]))/2; z = math.sqrt(max(0, 1-m[0][0]-m[1][1]+m[2][2]))/2
    b = max((w, 0), (x, 1), (y, 2), (z, 3))[1]
    if b == 0: q = [(m[2][1]-m[1][2])/(4*w), (m[0][2]-m[2][0])/(4*w), (m[1][0]-m[0][1])/(4*w), w]
    if b == 1: q = [x, (m[0][1]+m[1][0])/(4*x), (m[0][2]+m[2][0])/(4*x), (m[2][1]-m[1][2])/(4*x)]
    if b == 2: q = [(m[0][1]+m[1][0])/(4*y), y, (m[1][2]+m[2][1])/(4*y), (m[0][2]-m[2][0])/(4*y)]
    if b == 3: q = [(m[0][2]+m[2][0])/(4*z), (m[1][2]+m[2][1])/(4*z), z, (m[1][0]-m[0][1])/(4*z)]
    return q
def show(name, M):
    print(name); [print("   [% .7f % .7f % .7f % .7f]" % tuple(r)) for r in M]
    print("   t = (%.6f, %.6f, %.6f)  q_xyzw = (%.6f, %.6f, %.6f, %.6f)" % (M[0][3], M[1][3], M[2][3], *quat(M)))

t = ET.parse(sys.argv[1]).getroot()
J = {j.find("child").get("link"): (j.find("parent").get("link"), j) for j in t.findall("joint")}
def frame(link, root):
    M = [[float(i == j) for j in range(4)] for i in range(4)]
    while link != root:
        p, j = J[link]; o = j.find("origin")
        M = mm(T([float(v) for v in o.get("xyz").split()], [float(v) for v in o.get("rpy").split()]), M); link = p
    return M
OPT = T([0, 0, 0], [-math.pi/2, 0, -math.pi/2])          # camera body (x fwd, y left, z up) <- optical (z fwd, x right, y down)
TL, TC = frame("mid360_link", "torso_link"), frame("d435_link", "torso_link")
show("T_torso_mid360", TL); show("T_torso_d435(link, body convention)", TC)
show("T_mid360_d435(link)", mm(inv(TL), TC))
TO = mm(TC, OPT); show("T_torso_d435_depth_optical", TO)
show("T_mid360_d435_depth_optical", mm(inv(TL), TO))
show("T_d435_depth_optical_mid360  (p_cam = T p_lidar)", mm(inv(TO), TL))
COL = mm(TC, T([0, 0.015, 0], [0, 0, 0])); show("T_mid360_d435_color_optical (nominal +15 mm y)", mm(inv(TL), mm(COL, OPT)))
show("T_imu_in_torso_mid360", mm(inv(frame("imu_in_torso", "torso_link")), TL))
show("T_pelvis_mid360 (waist = 0)", frame("mid360_link", "pelvis"))
d = [TL[i][3]-TC[i][3] for i in range(3)]; print("baseline |lidar-camera| = %.4f m" % math.sqrt(sum(v*v for v in d)))
print("camera optical axis in torso:", [round(TO[i][2], 4) for i in range(3)], " pitch down deg:", round(math.degrees(math.asin(-TO[2][2])), 3))
print("lidar x,y,z axes in torso:", *[[round(TL[i][k], 4) for i in range(3)] for k in range(3)])
