# lingbot_review 进度
- [x] 通读两模块代码、测试、笔记与官方源码
- [ ] 正在跑测试、复现 score、parity 全 14 步、抗锯齿开环对照
- [x] 修复 lingbot_local.py(抗混叠/非有限检查/OpenVINO 移入)、worker.py(启动异常不再杀看门狗)、memory.py(时间不倒退)、加测试
- [ ] 后台: parity14.log（官方 14 步）、openloop_aa.log（抗混叠后重跑开环，结束行 done）；之后更新笔记第 4、7 节
- [x] parity14: 14 步最大 3.3e-6 m（1-6 张图）；doc1.py 已改两份笔记；只剩 openloop_aa 出数后改第 7 节
- [x] 全部完成：开环重跑、仿真 3 种子重跑、笔记更新、测试通过；已删 feat/ 与 snap/
