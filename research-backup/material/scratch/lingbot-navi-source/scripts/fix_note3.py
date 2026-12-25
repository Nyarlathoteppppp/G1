p = '/home/user/G1/docs/realtime/notes/lingbot-navi-source.md'
s = open(p, encoding='utf-8').read()
def rep(a, b):
    global s
    n = s.count(a); assert n == 1, (n, a[:70]); s = s.replace(a, b)
rep('合成实验里原样投影只有 2–6% 的 patch 有效；先按 patch 聚合再喂约 60%。',
    '合成实验里，点云累积 0.1–1 s 时原样投影只有 2–6% 的 patch 有效；先按 patch 聚合再喂约 60%。')
rep('只取路线终点 → 仿真器真值导航图寻路 → 前进 0.25 m / 转 30°               ctrl:638-657, goat/policy/habitat_follower.py:191',
    '只取路线终点 → 仿真器真值导航图寻路 → 前进 0.25 m / 转 30°               ctrl:638-657, loop/goat/policy/habitat_follower.py:191')
rep('GOAT 用真值 navmesh（`goat/policy/habitat_follower.py:191`）；LingBot 数据集用数据集自带的真值占据图（`loop/lingbot/occupancy.py:41-55`、`lingbot/occ_follower.py:67-118`）。',
    'GOAT 用真值 navmesh（`loop/goat/policy/habitat_follower.py:191`）；LingBot 数据集用数据集自带的真值占据图（`loop/lingbot/occupancy.py:41-55`、`loop/lingbot/occ_follower.py:67-118`）。')
rep('（`loop/common/map1/geometry.py:7-25`、`map1/memory.py:25-31`）', '（`loop/common/map1/geometry.py:7-25`、`loop/common/map1/memory.py:25-31`）')
rep('- **视角排序**：周期重规划可用渲染深度挑选定位视角（`ctrl:146-165`）。', '- **视角排序**：周期重规划可用仿真深度给观测方向排序，再挑一个方向做定位（`ctrl:146-165`）。')
rep('- **后果**：记忆更新频率上限在 0.3–2 Hz，必须后台双缓冲，不能放进控制环。',
    '- **后果**：即使在 Thor 级硬件上，记忆更新也只能到约 0.3 Hz（1.9 万点）至 2 Hz（约 5,000 点，外推），必须后台双缓冲，不能放进控制环。\n- **跨任务保留记忆有收益**：论文 Table 5（GOAT 子集，仿真几何）SR 为：跨请求保留全部记忆 68.60%，只留最近约 5 m 行程 61.73%，预先建好高覆盖记忆 75.04%。论文自己注明三组在不同软件版本上运行，不能严格比较。')
rep('| 640×480，HFOV 90°，pinhole，fx=320 | `loop/goat/run.py:57-61`、`loop/lingbot/environment.py:25-27`；样例 640×352，fx=320 |',
    '| 640×480，HFOV 90°，pinhole，fx=320 | `loop/goat/run.py:57-61`、`loop/lingbot/environment.py:25-27`；样例查询图 640×352，fx=320。但随仓库的样例记忆由 HFOV 120° 的视频采集（640×480，fx=184.75，`examples/sample_data/trajectory.json`），说明**建记忆和查询可以用不同视场角的相机** |')
rep('''feat, rgb = ext.extract(rgb_hwc_uint8)["features"], ...   # Qwen3_5ViTExtractor(ckpt, device=...), (R,C,2560) f32
T_map_cam = interpolate_pose(t_image)                     # 雷达 SLAM 位姿插值到曝光时刻，FLU，camera-to-world
pts_cam = inv(T_map_cam) @ deskewed_lidar_points          # 去畸变后，时间窗约 0.1–0.5 s
# 每个 32×32 patch：取落在该 patch 内的点，保留最近一层（最近深度 + 0.3 m），选离 patch 中心最近的一个
''', '''ext = Qwen3_5ViTExtractor(ckpt_dir, device="cuda:0")      # 画布 640×480，resize_mode="fixed"（等比缩放加黑边）
out = ext.extract(rgb)                                    # rgb: (H,W,3) uint8
feat, patch_rgb, geo = out["features"], out["patch_rgb"], out["spatial_geometry"]   # (15,20,2560) f32, (15,20,3) f32
T_map_cam = interpolate_pose(t_exposure)                  # 雷达 SLAM 位姿插值到曝光时刻，相机 FLU，camera-to-world
pts_map = deskew_to_map(scans, poses)                     # 时间窗约 0.1–0.5 s
pts_cam = transform(inv(T_map_cam), pts_map)              # x 前, y 左, z 上；x_cam = pts_cam[:, 0]
# 画布像素：s = geo["content_width"]/W；u = s*(cx - fx*y/x) + geo["padding_left"]；v = s*(cy - fy*z/x) + geo["padding_top"]
# patch 行列 = (v//32, u//32)。每个 patch 只留最近一层（最近深度 + 0.3 m），再选离 patch 中心最近的点：
# sel 是点下标，mask 是对应的 (row, col) 下标，两者一一对应
''')
rep('- 速度：公开代码在 CPU 上强制使用纯 PyTorch 的线性注意力实现（`nav/api.py:243-260`）。本机高负载（load 9–13）下，单层 GLA 2.2–5.7 s（提示长 350），24 层约 1–2 分钟/次前向；一次图像定位要 9 次前向，约 10–20 分钟【推算】。',
    '- 速度：公开代码在任何设备上都强制使用纯 PyTorch 的线性注意力实现（`nav/api.py:243-260`），它在 CPU 上是主要瓶颈。本机高负载（load 9–13）下，单层 GLA 2.2–5.7 s（提示长 350），24 层约 0.9–2.3 分钟/次前向；一次图像定位要 9 次前向，约 8–20 分钟【推算】。')
rep('总量降到约 12.6 GB【推算】，仍偏紧。', '总量降到约 12.7 GB【推算】（LoRA 和回归头仍为 FP32），仍偏紧。')
open(p, 'w', encoding='utf-8').write(s)
print('ok', len(s))
