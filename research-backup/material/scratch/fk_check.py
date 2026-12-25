import numpy as np, mujoco
from realtime.localization.leg_odometry import feet_in_pelvis, torso_in_pelvis
from realtime.calibration.kinematics import UrdfModel
u = UrdfModel.from_file("/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf")
L = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]; names = [f"{s}_{j}_joint" for s in ("left", "right") for j in L]
rng = np.random.default_rng(0); worst = 0
for _ in range(50):
    q = rng.uniform(-1, 1, 12); d = dict(zip(names, q)); w = rng.uniform(-.5, .5, 3); d.update(waist_yaw_joint=w[0], waist_roll_joint=w[1], waist_pitch_joint=w[2])
    f = feet_in_pelvis(q)
    for s, side in enumerate(("left", "right")):
        T = u.transform("pelvis", f"{side}_ankle_roll_link", d); worst = max(worst, np.abs(T[:3, :3] @ [0.035, 0, -0.035] + T[:3, 3] - f[s]).max())
    worst = max(worst, np.abs(u.transform("pelvis", "torso_link", d) - torso_in_pelvis(*w)).max())
print("largest difference to the URDF [m]:", worst)
