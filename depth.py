import numpy as np
import pyrealsense2 as rs

d = rs.context().query_devices()[0]
s = d.first_depth_sensor()
p = next(
    p
    for p in s.get_stream_profiles()
    if p.stream_type() == rs.stream.depth
    and p.format() == rs.format.z16
    and p.fps() == 30
    and p.as_video_stream_profile().width() == 640
    and p.as_video_stream_profile().height() == 480
)
print(p.as_video_stream_profile().intrinsics, s.get_depth_scale())
q = rs.frame_queue(2)
s.open(p)
try:
    s.start(q)
    try:
        t = []
        for i in range(60):
            f = q.wait_for_frame(3000)
            t.append(f.get_timestamp())
        a = np.asanyarray(f.get_data()).copy()
        print(
            "depth hz",
            59000 / (t[-1] - t[0]),
            "valid",
            np.mean(a > 0),
            "metres",
            np.percentile(a[a > 0], [5, 50, 95]) * s.get_depth_scale(),
        )
        np.save("depth.npy", a)
    finally:
        s.stop()
finally:
    s.close()
