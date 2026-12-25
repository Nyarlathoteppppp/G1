import numpy as np
from realtime.sensors.grandtour import GrandTourMission, _matrix
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
B = _matrix(m.tf["box_base"]) if "box_base" in m.tf else None
print("T_box_base entry\n", None if B is None else np.round(B, 4))
for n in ("depth_camera_front_lower", "depth_camera_front_upper", "depth_camera_left", "depth_camera_right", "depth_camera_rear_lower", "depth_camera_rear_upper", "hdr_front"):
    e = m.tf[n]
    T = _matrix(m.tf["livox_imu"]) @ (B if e["base_frame_id"] == "base" else np.eye(4)) @ np.linalg.inv(_matrix(e))
    z = T[:3, 2]                          # optical axis in the frame of the inertial sensor
    x = T[:3, 0]
    print(f"{n:26s} position in imu {np.round(T[:3,3],3)}  optical axis {np.round(z,3)}  right {np.round(x,3)}")
