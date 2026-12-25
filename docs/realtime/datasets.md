# 公开数据集

数据不入库。下面只写取得方法、格式和注意事项。更多候选（含 G1 彩色数据 KILVO、D435i 数据 M3DGR）见 [fusion-survey](https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/docs/realtime/notes/fusion-survey.md) 第 6.10 节。
**还没有找到同时具备“人形 + MID-360 + RGB + 全程真值”的公开数据。** 因此精度用四足数据评，冲击、步态和长走廊用 G1 数据评，两者都不能代替真机。

## GrandTour（四足，MID-360 倒装，毫米级真值）

ETH RSL 发布，免登录。官网写明 CC BY-SA 4.0，Hugging Face 页面标的是 MIT；两处不一致，本仓库按更严的 CC BY-SA 4.0 处理：由它生成的图片都署名，并沿用同一许可（见 [NOTICE](../../NOTICE)）。引用：Frey、Tuna 等，*GrandTour: A Legged Robotics Dataset in the Wild for Multi-Modal Perception and State Estimation*，arXiv:2602.18164。每个任务是一组按传感器分开的 tar，解开后是 zarr v2。

```bash
base=https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset/resolve/main
m=2024-11-02-21-12-51; out=~/data/grandtour/$m; mkdir -p $out/data $out/metadata
for f in livox_points livox_imu prism_position dlio_map_odometry hdr_front; do
  curl -L -C - --retry 5 -o $out/data/$f.tar "$base/$m/data/$f.tar"
done
for f in tf hdr_front hdr_front_caminfo livox_imu; do curl -L -o $out/metadata/$f.yaml "$base/$m/metadata/$f.yaml"; done

# 相机实验另外需要图像，约 0.6 GB。data/ 里的同名包只有时间戳和内参，图像在 images/，要自己解到 img/
mkdir -p $out/images $out/img
curl -L -C - --retry 5 -o $out/images/hdr_front.tar "$base/$m/images/hdr_front.tar" && tar xf $out/images/hdr_front.tar -C $out/img

bash realtime/run.sh bench lio_grandtour $out                    # 里程计精度
bash realtime/run.sh bench fusion_grandtour $out --camera hdr_front --stop 600
```

其他相机换掉名字即可。`2024-11-11-16-14-23` 上还用过：`alphasense_front_center`、`hdr_left`、`depth_camera_front_upper`、`depth_camera_front_lower`、`zed2i_left_images`、`zed2i_depth_image`，以及 `data/` 里的 `anymal_state_odometry`、`cpt7_ie_tc_odometry`、`tf`；`metadata/` 里取同名的 `.yaml` 与 `_caminfo.yaml`。全部用过的文件和校验和在备份分支的 `research-backup/material/env/data_sha256.txt`（见 [BACKUP_MANIFEST.md](../../BACKUP_MANIFEST.md)）。

本项目用过的任务：`2024-11-02-21-12-51`（植被，最小）、`2024-11-11-16-14-23`（室内外，相机实验都用它）、`2024-11-18-17-13-09`、`2024-12-09-09-41-46`、`2024-10-01-11-47-44`、`2024-11-14-13-45-37`（巷道，平移退化）。

注意：

- YAML 里存的是 `T_child_box`，与字段名的字面意思相反。检查外参必须看投影叠加图，不能只看轨迹误差。
- 棱镜相对 IMU 的杆臂没有公开，评测时与刚体对齐一起估计，误差略偏乐观。
- 四足的角速度 P95 不到 G1 的三分之一，只用它会低估难度。

## HR²-KILO（真实 G1，MID-360 倒装，无相机）

Google Drive，未注明许可，只用于评测，不再分发。ROS 1 bag，本项目用 `rosbags` 读取，不需要 ROS。

```bash
get() { curl -L -C - --retry 5 -o ~/data/hr2kilo/$1.bag "https://drive.usercontent.google.com/download?id=$2&export=download&confirm=t"; }
mkdir -p ~/data/hr2kilo
get spin           1V9YzEZZy6UQkLdZ-N3SALhO_Zv0o29X7      # 250 MB，原地转
get run            1hXwaKWFfJhtLN5WXMpNcp14yvmy-t4lg      # 388 MB
get short_corridor 1JE2-tIr2FAxryt6z475KiHsulR_GDSRx      # 1.35 GB
get long_corridor  1mTgwdm6NVuRE2aKnYhxo-yQiy6PcEIL6      # 4.66 GB，18 分钟

bash realtime/run.sh bench lio_bag ~/data/hr2kilo/run.bag --offset 0.0087
bash realtime/run.sh bench long_run ~/data/hr2kilo/long_corridor.bag
```

话题：`/livox/lidar`（Livox 自定义格式）、`/livox/imu`（单位 g）、`/g1/joint_state`（已换算成双脚位置和速度，不是关节角）。

注意：

- **IMU 时间戳比点云晚约 8.7 ms**，要么传 `--offset 0.0087`，要么在配置里设 `imu_delay`。漏掉时墙面会变厚，旧版里程计在长走廊会发散，而 ATE 几乎看不出来。
- 没有真值，只能看首尾闭合误差和地图厚度。
- 加速度在行走冲击时会触到 ±4 g 量程。

## 只在接入 LingBot 时需要

- LingBot-Navi 代码：`github.com/Robbyant/lingbot-navi`（Apache-2.0，全局模型的位姿头改自 Pi3，许可标题写有非商业用途，商用前向上游确认）。本项目核对的提交是 `3036732`。
- 权重只需局部规划器的两部分（视觉塔 667 MB、规划头 34.3 MB），取法见 [lingbot-local-bridge](https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/docs/realtime/notes/lingbot-local-bridge.md)。
- LingBot-Map 2.0 为 CC BY-NC 4.0，本系统不依赖它。
