p='/home/user/G1/realtime/tests/test_semantic_memory.py'
s=open(p).read()
s=s.replace('''# ---- goals ----''','''def test_mapper_places_late_features_after_a_loop_closure():
    from types import SimpleNamespace as NS

    cam = CameraModel("c", 640, 480, np.array([[320.0, 0, 319.5], [0, 320, 239.5], [0, 0, 1]]), T_imu_cam=make(R_WORLD_CAM))
    pose = {"T": np.eye(4)}
    pts = wall(3.0, -4, 4, -3, 0.4)
    core = NS(lio=NS(state_at=lambda t: (pose["T"], np.zeros(3), np.zeros(3), 0.0), last_points_imu=lambda: transform(inv(pose["T"]), pts)),
              local=NS(dynamic_index=np.zeros(0, int)), backend=NS(current_id=0, keyframes=[], T_map_odom=np.eye(4)))
    m = SemanticMapper(core, cam, MapperConfig(memory=MemoryConfig()), SpatialMemory(feature_dim=DIM))
    image = np.full((480, 640, 3), 100, np.uint8)
    m.on_scan(1.0, pose["T"])
    assert m.offer_image(image, 1.0) and m.take() is None                # waits for the scans after the exposure
    m.on_scan(1.4, pose["T"])
    o = m.take()
    assert o is not None and np.allclose(o.points_odom[:, 0], 3.0, atol=1e-4)
    assert not m.offer_image(image, 1.5)                                 # the view has not changed
    pose["T"] = make(None, [0.8, 0, 0])
    assert m.offer_image(image, 1.6)
    core.backend.keyframes.append(NS(T_odom_imu=np.eye(4), T_map_imu=make(None, [0.0, 0.0, 1.0])))
    m.insert(o, np.ones((15, 20, DIM), np.float32))                      # keyframe 0 has been moved up by 1 m meanwhile
    assert len(m.memory) > 50 and abs(m.memory.positions[:, 2].max() - 1.4) < 0.1


# ---- goals ----''')
s=s.replace('''from realtime.semantic_memory.memory import''','''from realtime.semantic_memory.mapper import MapperConfig, SemanticMapper
from realtime.semantic_memory.memory import''')
open(p,'w').write(s)
