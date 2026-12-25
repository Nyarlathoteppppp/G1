import re
D=open('draft_backup.md',encoding='utf-8').read()
parts=re.split(r'(?m)^### (R\d+)\. ?',D)[1:]
R={parts[i]:parts[i+1].strip('\n') for i in range(0,len(parts),2)}
def sub(k,a,b,n=1):
    assert R[k].count(a)==n,(k,R[k].count(a),a[:80]); R[k]=R[k].replace(a,b)
def cut_bullet(k,start):
    lines=R[k].split('\n'); idx=[i for i,l in enumerate(lines) if l.startswith(start)]
    assert len(idx)==1,(k,start,len(idx)); return lines, idx[0]
def pop_bullet(k,start):
    lines,i=cut_bullet(k,start); b=lines.pop(i); R[k]='\n'.join(lines); return b
del R['R5']
sub('R9','`gct_stream.py:385`' if '`gct_stream.py:385`' in R['R9'] else 'models/gct_stream.py:385','models/gct_stream.py:372' )
pop_bullet('R10','- GitHub Issues：')
sub('R17','重要更正：灵波确有一篇在 Unitree G1 真机上跑的 RGB 导航论文 —— LHNav（不叫 LingBot）','LHNav：灵波参与、在 Unitree G1 真机上跑过的 RGB 导航论文（不叫 LingBot）')
ap=pop_bullet('R19','- **AutoPath 仓库核实**'); R['R18']+='\n'+ap
sub('R20','2026 年新的 RGB 导航基础模型（arXiv 摘要/正文核实中）','2026 年新的 RGB 导航基础模型（arXiv 摘要与正文）')
sub('R20','第三方页面称官方 README 表示不计划放权重（待核实仓库）。','README:23 写明没有放权重的计划（见 R21）。')
sub('R20','（许可证核实中）','（许可证见 R21）')
sub('R22','MBZUAI RCL？单位待核','MBZUAI')
pop_bullet('R23','- 更正 R22')
sub('R1','峰值显存约 18.1 GiB；','峰值显存 18.07–18.16 GiB；另有原生算子的 BF16 版 466.42 ms（路点平均差 3.42 cm），在它上面改 FP8 得 361.23 ms（10.86 cm）、14.28 GiB；')
sub('R23','默认 `control_mode: "wireless_controller"`、','节点声明的默认值（`unitree_control.py:29`）和 G1 启动文件加载的 `config/unitree_params.yaml` 都是 `control_mode: "wireless_controller"`；另有 `sport_cmd` 模式（WebRTC 版 `SPORT_CMD["Move"]`），源码 `:140` 注释把它标成 default，是过时注释，而且它的 `future.result()` 没有超时，断线会卡住回调。')
sub('R8','世界系=首帧系','世界系由前 8 帧初始化时确定（论文 §3）')
sub('R26','光源 Light Origins','Light Origins')
sub('R25','`livox_ros_driver2 msg_MID360_launch.py` + ZED/D435i','`livox_ros_driver2 msg_MID360_launch.py` + 外接 ZED（`start_zedsdk.sh`）')
R['R19']+='\n- **X-Nav 的接口细节**（正文图 9、§5、§6）：MELIOR-N 输出像素目标（带距离、方位、终点朝向）、极坐标目标、原地转或停止；雷达给像素测距，目标锚定到里程计，避障层绕开静态和动态障碍，下一帧约 4 s 后才取。末段接近由开放词汇检测 + SAM3 + 雷达掩码点完成。不用现场地图，但用 2,500 条数字孪生轨迹做过现场微调；局限是一条路线、一个楼层。'
ab=pop_bullet('R24','- ABot-Recon 论文表 6'); R['R22']+='\n'+ab
R['R27']='''G1 上的视觉导航都外加了相机（细读过的 12 个系统）
- D455 共 8 个：RANGER（1.29 m，自制 2-DoF 头）、DualVLN（下倾 15°）、NavFoM、FSR-VLN、VGP-Nav、EgoActor、TANGO（D455 朝前 + D435i 朝下）、EgoNav（装在胸前，另有 T265）。
- 其他 4 个：LHNav（头顶支架 Gemini 335L）、SysNav（Ricoh Theta Z1 全景）、ASENA（桅杆全景 + 头部 OAK）、HoloAgent（`robots/unitree/scripts/run_sensors.sh` 启动外接 ZED）。
- 没有一个只靠 G1 自带的下俯 D435i。与 lingbot-navi-source.md 第 1 节第 10 条一致。'''
R['R32']='''其余核实过、正文没有展开的事实
- **TANGO**（2609.09158）：G1，D455 朝前、D435i 朝下；大模型在 RTX PRO 6000 服务器，SONIC 跟踪器在板载 Orin NX；单次约 0.5 s。【论文】
- **FSR-VLN**（2509.13733 v3）：G1 + D455 + MID-360，位姿来自 FAST-LIVO2；真机 87 条指令；快匹配 1.5 s，慢推理（GPT-4o）5.5 s；需要预先建好的场景图。【论文】
- **InternNav 真机客户端**（`/home/user/ref/internrobotics/internnav` `7a5c624`，`scripts/realworld/`）：订阅 `/camera/camera/color/image_raw`、`/odom_bridge`，发布 `/cmd_vel_bridge`；MPC 期望 0.3 m/s，上限 0.4 m/s、0.4 rad/s（`controllers.py:15`）；服务端写死了指令和单位相机位姿，不能直接用。【源码】
- **HumanoidVLN**（2608.12860）：Isaac Sim 里的 G1/H1 基准，最好的平均成功率 43.55%（JanusVLN）。**LiveVLN**（2604.19536）：重叠推理与执行，等待时间最多减少 77.7%。【论文摘要】
- **HoloNav-0**（HoloAgent-1 的导航部分）：全景 RGB-D、无先验地图主动探索，仓库说 2027 年 1 月放出。与 HarnessNav-0（2612.01281）不是一回事。
- **灵波非导航产品**：World 1.0 示例命令用 8 张 GPU；World 2.0 有 14B 和 1.3B；VLA 2.0 为 6B，可控双臂到含移动底盘的全身；Touch 输入 `[B,T,5,M,3]` 触觉张量。第三方 DuoRT 把 VLA 2.0 跑到 75 ms、约 10 GB（HF vla-v2-6b 讨论 #3，自述）。
- **主要网页**：官网 https://technology.robbyant.com/lingbot-navi 、https://technology.robbyant.com/lingbot-map-v2 ；报道 https://tech.ifeng.com/c/8yOWLKtS27Y 、https://www.pingwest.com/a/319952 、https://hub.baai.ac.cn/view/60128 、https://ai-bot.cn/lingbot-map-2-0/ 、https://pandaily.com/robbyant-lingbot-map-2-lingbot-navi （写明完整 GCR 权重未放出）；Depth 2.0 公告 https://www.roboticstomorrow.com/news/2026/07/07/robbyant-unveils-lingbot-depth-20-and-lingbot-vision-to-redefine-robotic-spatial-perception/26812/'''
G=[('A.1 灵波官方产品',['R1','R2','R6','R3','R24','R4','R7','R10','R8','R9','R12','R13','R11']),
   ('A.2 灵波参与、但不叫 LingBot 的论文',['R17','R18']),
   ('A.3 其他 RGB 导航模型',['R14','R16','R19','R20','R21','R26','R31','R32']),
   ('A.4 G1 上的系统与独立评测',['R15','R27','R28','R23','R25','R29','R30']),
   ('A.5 流式三维重建',['R22'])]
used=[k for _,ks in G for k in ks]; assert sorted(used)==sorted(R),(set(R)^set(used))
out=[open(f'body{i}.md',encoding='utf-8').read().rstrip('\n') for i in (1,2,3)]
out.append('## 附录 A. 证据条目\n\n编号是调查时的先后顺序，这里按主题重排。正文没有写全的行号、原文和数字在这里查。R5（Navi 成绩表）已并入 4.2。')
for title,ks in G:
    out.append('### '+title)
    for k in ks:
        head,_,rest=R[k].partition('\n')
        out.append(f'#### {k}. {head.strip()}\n\n{rest.strip()}')
txt='\n\n'.join(out)+'\n'
open('final.md','w',encoding='utf-8').write(txt)
refs=set(re.findall(r'\[(R\d+)\]',txt)); print('refs',sorted(refs,key=lambda s:int(s[1:]))); print('missing',refs-set(R)); print('unreferenced',sorted(set(R)-refs))
print('bytes',len(txt.encode()),'lines',txt.count('\n'))
