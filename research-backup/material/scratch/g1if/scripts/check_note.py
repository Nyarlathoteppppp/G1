import sys, time, numpy as np
sys.path[:0] = ["/tmp/claude-0/s/952302915169/scratchpad/g1if/from_note", "/tmp/claude-0/s/952302915169/scratchpad/g1if/scripts"]
import g1_walker_min as M, g1_sim as S
R = "/home/user/ref/unitreerobotics/unitree_rl_gym/"; a = (R + "resources/robots/g1_description/scene.xml", R + "deploy/pre_train/g1/motion.pt")
A, B = M.G1Walker(*a), S.G1Walker(*a); worst = 0
for i in range(5000):
    c = (.5, 0, 0) if i < 2500 else (0, 0, .5); A.substep(c); B.substep(c); worst = max(worst, abs(A.d.qpos - B.d.qpos).max())
print("max |qpos diff| over 10 s:", worst, " | site pose diff:", max(abs(A.d.site(n).xpos - B.d.site(n).xpos).max() + abs(A.d.site(n).xmat - B.d.site(n).xmat).max() for n in ("lidar", "camera")), "| lidar z %.3f" % A.d.site("lidar").xpos[2], "| gyro", np.round(A.d.sensor("lidar_gyro").data, 3))
t = time.time(); [A.substep((.5, 0, 0)) for _ in range(5000)]; print("real-time factor %.0fx" % (10 / (time.time() - t)))
