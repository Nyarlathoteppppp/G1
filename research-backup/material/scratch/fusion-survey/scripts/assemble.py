import re
B='/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/'
N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
a=open(B+'main_a.md').read();b=open(B+'main_b.md').read();old=open(N).read()
open(B+'note_before_rewrite.md','w').write(old)
def sub(s,x,y,cnt=1):
    assert s.count(x)>=1,('missing',x[:80]); return s.replace(x,y) if cnt==0 else s.replace(x,y,cnt)
# ---- main text fixes
a=sub(a,'3. **MID-360 有三个问题，所有开源默认配置都没有处理：**','3. **MID-360 有三个问题，本次查过的所有开源 MID-360 配置都没有处理：**')
a=sub(a,'离地 1.25 m 时只看到前方','按离地 1.25 m 推算（高度待实测），只看到前方')
a=sub(a,'R3LIVE 的贝叶斯着色在 1280×720 下平均 137 ms/帧（i5-13490F），并且与 LIO 共用一把锁，不能直接照搬','R3LIVE（含贝叶斯着色）在 KILVO 论文的 1280×720 测试里平均 137 ms/帧（i5-13490F），并且视觉与 LIO 共用一把锁，不能直接照搬')
a=sub(a,'| MIT：livox_ros_driver2、DLIO','| MIT：livox_ros_driver2（驱动可以直接改）、DLIO')
a=sub(a,'FAST-Calib、Voxel-SLAM、KILVO、HR²-KILO | 非商用','FAST-Calib、Voxel-SLAM、KILVO、HR²-KILO | 非商用')
a=sub(a,'GPL-2.0：FAST-LIO2、Point-LIO（含 GPL 部件）、FAST-LIVO2、R2LIVE、R3LIVE、VoxelMap','GPL-2.0：FAST-LIO2、Point-LIO（含 GPL 部件）、FAST-LIVO2、R2LIVE、VoxelMap')
a=sub(a,'3. FAST-LIVO2 用 `ros::Time::now()` 作里程计时间戳，把观测年龄藏掉了；下游无法判断位姿是否过期。','3. FAST-LIVO2 用 `ros::Time::now()` 作里程计和点云的时间戳（`src/LIVMapper.cpp:1340,1187`），把观测年龄藏掉了，下游无法判断位姿是否过期。')
a=sub(a,'（`src/laserMapping.cpp`）。\n2. FAST-LIO2','（`src/laserMapping.cpp:846-848`）。\n2. FAST-LIO2')
a=sub(a,'关键帧上下文**随帧数线性增长**，默认 320 关键帧','关键帧上下文**随帧数线性增长**，默认 320 关键帧，硬上限 1024')
b=sub(b,'平面 (q, n)：        Σ_{q,n} = Σ_i J_i Σ_w,i J_iᵀ','平面 (n, q)：        Σ_{n,q} = Σ_i J_i Σ_w,i J_iᵀ')
b=sub(b,'P_vv ← P_vv + R diag(e_i) Rᵀ (κ·g·Δt)²，κ ≈ 1     # [推断]，约 5 cm/s / 采样','P_vv ← P_vv + (κ·g·Δt)² · (R e_i)(R e_i)ᵀ，κ ≈ 1     # [推断]，约 5 cm/s 每采样')
b=sub(b,'关键帧上下文线性增长，默认上限 320 帧','关键帧上下文线性增长，默认 320、硬上限 1024 关键帧')
b=sub(b,'马氏距离过大时不更新均值、只增大方差；','马氏距离过大的点丢弃，并增大该格方差；')
b=sub(b,'全局快门彩色 1600×1200 级 20 Hz','全局快门彩色 1600×1200@20 Hz')
b=sub(b,'该估计没有补平移，可能带毫秒级偏差。','后两列与第一列的扫描抽样略有不同，不影响结论。该估计没有补平移，可能带毫秒级偏差。')
b=sub(b,'| 决定时间戳质量和 100 ms 攒包延迟 | 看驱动配置；','| 决定时间戳质量和 100 ms 攒包延迟；G1 内网上能否由 Orin NX 作 PTP 主时钟也未知 | 看驱动配置；')
# ---- appendix
i=old.index('### P1. ');app=old[i:]
secs=re.split(r'(?m)^(?=### P\d+)',app);S={}
for s in secs:
    m=re.match(r'### P(\d+)',s)
    if m: S[int(m.group(1))]=s.rstrip()+'\n'
assert sorted(S)==list(range(1,28)),sorted(S)
def take(k,start,end=None):
    """cut a bullet starting with `start` out of section k"""
    s=S[k];x=s.index(start);y=s.index('\n',x)+1 if end is None else s.index(end,x);t=s[x:y];S[k]=s[:x]+s[y:];return t
S[5]=sub(S[5],'普通 Mid-360 的出厂量程手册未写明 → 待实机核实。','普通 Mid-360 的出厂量程手册未写明；P13 用两台设备的数据确定为 ±4 g。')
S[6]=sub(S[6],'旋转见下方公式节','旋转矩阵见正文 6.1')
S[8]=sub(S[8],'STD：GPL-2.0；BTC：仓库内无许可证声明 → 视为保留全部权利','STD：README:159-163 声明 GPLv2 且限个人/学术用途（无 LICENSE 文件）；BTC：无任何许可证声明 → 视为保留全部权利')
S[13]=sub(S[13],'这与 P5 中“未同步时驱动用主机收包时刻打时间戳”的源码结论一致：公开 G1 数据没有启用 PTP。','点云包间隔这样成簇，符合 P5 中“未同步时驱动用主机收包时刻打时间戳”的行为，因此公开 G1 数据很可能没有启用 PTP [推断]。IMU 抖动本身不能作证据：经 PTP 同步的 GrandTour 设备 IMU 间隔抖动相近（中位 4.97、P99 5.94、最大 6.07 ms，对照 G1 的 4.96、6.25、6.51 ms）。')
ind=take(19,'- **P13 独立复核**');cmp_=take(19,'- 同一任务里 ANYmal')
S[13]=S[13].rstrip()+'\n\n'+ind.replace('- **P13 独立复核**：','**另一台设备的复核**：')+'\n'+cmp_.replace('- 同一任务里 ANYmal','**与四足对比**：同一任务里 ANYmal')
S[14]=sub(S[14],'表 3-18 与 Table 3-x「Color Sensor OV2740」。','Table 3-49（D435/D435i 一列写明 Color Sensor OV2740，H69/V42/D77）及彩色传感器属性表（Rolling Shutter）。')
S[14]=sub(S[14],'以中间行为基准则为 ±7 px。','以中间行为基准则为 ±7 px。时间戳的准确语义见 P27。')
S[16]=sub(S[16],'BSD-3 类（见仓库）','BSD-3');S[16]=sub(S[16],'| HeLiMOS Livox F1 95.3 | 见仓库 |','| HeLiMOS Livox F1 95.3 | MIT |');S[16]=sub(S[16],'GPL-3 / 非商用（以仓库为准）','GPL-3.0 / CC BY-NC-SA 4.0')
md=take(18,'- **P16 补充 · M-detector**');lic=take(18,'- **许可证核实（P16）**')
S[16]=S[16].rstrip()+'\n\n'+md.replace('- **P16 补充 · M-detector**','- **M-detector**')+lic.replace('- **许可证核实（P16）**：DUFOMap BSD-3；**FreeDOM MIT**；ERASOR GPL-3；Removert CC BY-NC-SA 4.0。DUFOMap 默认参数','- DUFOMap 默认参数')
S[15]=sub(S[15],'| 需 GPU 跑 SAM | 未见验证 | 见仓库 |','| 需 GPU 跑 SAM | 未见验证 | 仓库无声明 |')
S[18]=sub(S[18],'- **许可证核实（P18）**：**Scan Context 官方实现','- **许可证**：**Scan Context 官方实现')
S[18]=sub(S[18],'STD 与 BTC 仓库没有 LICENSE 文件，按“未授权”处理。','STD 在 README:159-163 声明 GPLv2 且限个人/学术用途；BTC 没有任何许可证声明，按“未授权”处理。')
S[19]=sub(S[19],'### P19. 数据集核实记录（进行中）','### P19. 数据集核实记录')
S[19]=sub(S[19],'- **KILVO**：G1 实机、MID-360+D455 彩色+关节+VICON，是**唯一找到的“人形+MID-360+RGB+真值”公开数据**，但放在 OneDrive，本环境 403，未能核实大小。','- **KILVO**：G1 实机、MID-360 + D455 彩色 + 关节。真值**只有首尾相对位姿**（机械装置测量，论文 §VI-A）；论文里出现的 VICON 属于 LIKO 数据集，不是 KILVO 自采数据。放在 OneDrive，本环境 403，大小未核实。雷达到 D455 彩色外参见其 `dataset_info.md`：Pcl=[0.038862, 0.120302, −0.121405]，内参 1280×720 fx 623.87 fy 623.52 cx 655.14 cy 355.73。\n- **LIKO**（arXiv 2404.18047）：BHR-B3 双足，VLP-16 + Xsens IMU + 关节，VICON 真值；没有 MID-360，没有相机。')
fine=take(22,'- **P20 细化**');mag=take(22,'- 量级：1 rad/s');sup=take(22,'- **旁证**');box=take(22,'- Boxi 时间误差实验')
S[20]=sub(S[20],'两段独立数据的最优值都在 +10 ms 附近：同一物理时刻，MID-360 的 IMU 时间戳比点云时间戳**晚约 10 ms**（细化与归因见下）。','两段独立数据的最优值都在 +10 ms 附近，即同一物理时刻，IMU 时间戳比点云时间戳晚。')
fine=fine.replace('- **P20 细化**','- **细化**').replace('得到 +9.0 ms [4.9, 11.8]。','得到 +9.0 ms [4.9, 11.8]（80 帧，平均 0.71 rad/s）；放宽到 >0.3 rad/s 时为 +10.9 ms [5.4, 14.3]。')
S[20]=S[20].rstrip()+'\n\n'+fine+mag+sup+box
order=[1,2,3,4,5,6,7,8,9,10,11,12,13,14,27,15,16,17,18,19,20,21,22,23,24,25,26]
app='\n'.join(S[k].rstrip()+'\n' for k in order)
head='''
## 附录：逐条依据（P1–P27）

编号沿用调查顺序。文中“脚本”均在 `/tmp/claude-0/s/952302915169/scratchpad/fusion-survey/scripts/`，参考仓库克隆在 `/home/user/ref/<owner>/<repo>`。两处都不入库，会随环境清理。

'''
out=a.rstrip()+'\n'+b.rstrip()+'\n'+head+app
out=re.sub(r'\n{3,}','\n\n',out)
open(N,'w').write(out);print(len(out.encode()),out.count('\n'))
