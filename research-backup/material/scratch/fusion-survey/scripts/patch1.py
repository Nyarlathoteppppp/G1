N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y):
    global s
    assert s.count(x)==1,(s.count(x),x[:90]); s=s.replace(x,y)
sub('两台设备、有无 PTP 都接近 9 ms，说明这个偏移来自 MID-360 内部的 IMU 通路延迟（例如数字滤波群延迟），不是主机打时间戳造成的 [归因为推断]。','两台设备、有无 PTP 都接近 9 ms，说明这个偏移来自设备内部，不是主机打时间戳造成的。')
sub('FAST-LIO2、FAST-LIVO2、KILVO 的 MID-360 配置都没有补偿这个量。','FAST-LIO2（`config/mid360.yaml:5` `time_offset_lidar_to_imu: 0.0`）、Faster-LIO、KILVO、HR²-KILO 的 MID-360 配置都没有补偿这个量。')
a=s.index('- **旁证**：Boxi 论文表 VI');b=s.index('\n',a)+1
s=s[:a]+'''- **独立闭合检验**（GrandTour 最小任务，全部设备经 PTP 或硬件打时间戳；脚本 `scripts/imu_closure.py`）[实验]：用三轴角速度对齐，MID-360 内置 IMU 比另外三台 IMU **都晚**：比 CPT7 内的 HG4930 晚 4.32 ms（分段标准差 0.34）、比 ADIS 晚 5.78 ms、比 STIM320 晚 3.20 ms。Boxi 论文表 VI 给出的 −3.97 ± 1.16 ms（MID-360 内置 IMU 相对 HG4930）与此大小一致，符号含义也由此确定。

  | 点云 → 某 IMU 的偏移 | 用该 IMU 去畸变直接估计（80 帧） | 由“点云→内置 IMU 9.3 ms”减去上面的 IMU 间偏移推算 |
  | --- | --- | --- |
  | 内置 IMU | +9.3 ms [3.8, 11.9] | — |
  | HG4930 | +7.5 ms [−2.4, 8.7] | +5.0 ms |
  | ADIS | +2.3 ms [−2.2, 6.2] | +3.5 ms |
  | STIM320 | +6.8 ms [−0.6, 9.7] | +6.1 ms |

  两列互相吻合。因此约 9 ms 的偏移里，**3~6 ms 是内置 IMU 自身偏晚（证据强）**，其余几毫秒是点云时间戳相对其它 IMU 偏早（证据弱，区间都接近或包含 0）。
- **对相机融合的直接后果**：把相机与内置 IMU 对齐，不等于与点云对齐。应写成 `δ(点云→相机) = δ(点云→内置 IMU) + δ(内置 IMU→相机)`，第一项就是 8.7 ms；漏掉它，P95 角速度下会差约 7.5 px。
'''+s[b:]
sub('   - 内置 IMU 的时间戳比点云**晚约 8.7 ms** [实验，P20]。角速度 1 rad/s 时相当于 0.5°，在 5 m 处是 4.4 cm。','   - 内置 IMU 的时间戳比点云**晚约 8.7 ms** [实验，P20]。角速度 1 rad/s 时相当于 0.5°，在 5 m 处是 4.4 cm。同一现象在另一台经 PTP 同步的设备上也出现，且该设备的内置 IMU 比另外三台 IMU 都晚 3~6 ms。')
sub('| 相机 ↔ 雷达 | D435i 内置陀螺与 MID-360 陀螺互相关，不依赖图像特征 | LI-Init 公式，P11 |','| 相机 ↔ 雷达 | D435i 内置陀螺与 MID-360 陀螺互相关，不依赖图像特征；再加上“点云→内置 IMU”的 8.7 ms 才是相机与点云的偏移 | LI-Init 公式，P11、P20 |')
open(N,'w').write(s);print('ok',len(s.encode()))
