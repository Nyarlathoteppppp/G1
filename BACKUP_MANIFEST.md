# BACKUP_MANIFEST · 备份清单（2026-12-25）

这是研究暂停时的科研备份，不是软件发布。怎么用见 [RESUME.md](RESUME.md)。

## 1. 备份在哪里

| 位置 | 内容 |
| --- | --- |
| 分支 `claude/g1-realtime-navigation` | 全部源码、测试、文档、图。**以它为准** |
| 分支 [`claude/g1-research-backup-20261225-0808Z`](https://github.com/Nyarlathoteppppp/G1/tree/claude/g1-research-backup-20261225-0808Z) | 暂停时的源码，加上 `research-backup/` 目录：没进仓库的脚本、原始结果和审查结论 |
| [备份分支的 ZIP](https://github.com/Nyarlathoteppppp/G1/archive/refs/heads/claude/g1-research-backup-20261225-0808Z.zip) | GitHub 自动生成，内容同上 |

**没有 Git 标签，也没有 Release。** 云端会话没有这两项权限：推送标签返回 403，创建 Release 的答复是“not permitted for this session type”。需要的话由仓库所有者在网页上建：Releases → Draft a new release → 标签填 `research-backup-20261225-0808Z`，Target 选上面的备份分支 → 勾选 Set as a pre-release，说明写“科研备份快照，不是正式软件版本”。Release 页会自动附上该分支的 Source code (zip)，不用另外上传。

`main` 由仓库所有者维护，没有改动。合入前的旧工作分支（`wt/faults`、`wt/find`、`wt/monitor` 等）的内容都已在研究分支里，没有单独推送；它们的原始提交在 `research-backup/git/old-branches.bundle` 里。

备份分支只用来存档：不要合并，不要在上面开发。它让完整克隆多下载约 20 MB；转存到 Release 之后可以删掉。

## 2. `research-backup/` 里有什么

| 路径 | 内容 |
| --- | --- |
| `material/scratch/`、`material/work/` | 没进仓库的实验脚本、原始结果、笔记；含正式评测 r1、r2 的逐次结果 |
| `material/reviews/` | 独立审查和调研的结论原文，以及派发用的脚本 |
| `material/env/` | 五个 Python 环境的包版本、93 个第三方仓库的地址与提交、公开数据和权重的校验和、系统工具版本 |
| `git/old-branches.bundle` | 合入前的旧分支和 11 个悬空提交，要在本仓库的克隆里使用 |
| `NOT_IN_BACKUP.tsv` | 没备份的文件逐项列表：1 MB 以上逐个列，小的按目录汇总 |
| `SHA256SUMS` | 每个文件的校验和 |

## 3. 没有备份的内容

都能重新下载或重新生成。大小是暂停时在云端机器上的占用。

| 内容 | 大小 | 用途 | 没备份的原因 | 怎么取回 |
| --- | --- | --- | --- | --- |
| GrandTour 六段：`2024-11-11-16-14-23`（6.3 GB，含图像）、`2024-10-01-11-47-44`（1.4）、`2024-12-09-09-41-46`（1.3）、`2024-11-18-17-13-09`（1.1）、`2024-11-14-13-45-37`（0.9）、`2024-11-02-21-12-51`（0.5） | 12 GB | 里程计精度、融合、标定、物体地图 | 公开数据，不再分发 | [datasets.md](docs/realtime/datasets.md)，12 月 25 日抽查过地址有效 |
| HR²-KILO：`long_corridor.bag`（4.7 GB）、`short_corridor.bag`（1.4）、`run.bag`（0.4）、`spin.bag`（0.3） | 6.7 GB | 真实 G1 的里程计、断流、长时间建图 | **没有写明许可，不能再分发** | [datasets.md](docs/realtime/datasets.md)，同上。来源若下线就取不回来，建议你自己另存一份 |
| LingBot-Navi 权重：视觉塔（667 MB）、规划头（34 MB） | 0.7 GB | 局部规划器 | 模型权重不上传 | `python fusion/prepare_local.py --download --out DIR` |
| 上述权重导出的 ONNX 图：`vision_640x480_fp32.onnx`（1330 MB）、`head_6x300_fp32.onnx`（37 MB） | 1.4 GB | 同上 | 模型权重不上传 | `realtime/vision/export_onnx.py`，几分钟 |
| 检测器权重 `google/owlv2-base-patch16-ensemble`（620 MB）、`google/owlvit-base-patch32`（613 MB）、`IDEA-Research/grounding-dino-tiny`（689 MB） | 1.9 GB | 按名字找东西；后两个只用于比较 | 模型权重不上传 | Hugging Face，同名 |
| 宇树 G1 模型与行走策略 | 0.2 GB | 仿真 | 第三方文件 | `bash realtime/run.sh sim-assets` |
| 约 90 个第三方仓库的克隆，含 `Robbyant/lingbot-navi`、`lingbot-map`、`lingbot-map-v2`、宇树 SDK | 8 GB | 源码阅读、接口核对 | 第三方代码 | 地址与提交在 `material/env/third_party_repos.tsv` |
| 下载的论文、网页、演示视频 | 2.9 GB | 文献调查 | 有版权 | 链接在 `docs/realtime/notes/`，文件名在 `NOT_IN_BACKUP.tsv` |
| 仿真存下来的地图：重定位和找物试验的 `color.npz`、`keyframes.npz` 等，单个 300 KB 以上 | 0.15 GB | 重定位、找物的输入 | 放进 git 会让每次克隆多 125 MB | 同目录的脚本重新生成；逐次结果是文本，已备份 |
| 中间缓存（`.pkl`、`.npy`、`.npz`） | 15 GB | 加速重复试验；里程计逐帧缓存、渲染用的地图、相机监测的回放 | 太大，可重新生成 | 同目录的脚本加公开数据或仿真 |
| 截图与渲染图 | 0.6 GB | 检查网页和首页 | 可重新生成 | 入选的在 `docs/images/` |
| Python 环境、编译产物 | 10 GB | – | 可重新生成 | `realtime/run.sh setup`、`build`；其他环境见 `material/env/` |
| 对话转录 | 0.4 GB | 研究过程的原始对话 | 含个人信息，不能公开 | 不取回；其中的实验输出和审查结论已提取到 `material/` |

**不在云端环境里、因此也不在备份里的**：你自己采集的现场数据（雷达原始文件、手机视频、场地标注）。这台机器上没有它们，仓库的 `.gitignore` 也一直挡着。请确认你本地留有副本。

## 4. 无法重新生成的东西

暂停时检查过，**没有发现“无法重新生成、又没有备份”的研究文件**。两点说明：

- 对话转录无法重新生成，因为含个人信息没有公开；研究内容已提取。
- HR²-KILO 录包和 Google Drive 上的其他公开文件依赖原作者继续提供。

锁步仿真的结果可以逐位重现；墙钟仿真和耗时测量每次会有差别，它们的原始输出已在材料里。

## 5. 核对结果

暂停时的代码（提交 `24fec16`，4 核 x86，2026-12-25）：

- 实时系统全量测试：659 项通过，5 项跳过，4 项标为已知缺陷（步速记忆，见 [NEXT_STEPS.md](NEXT_STEPS.md) 第 1 项），0 失败。
- 原离线流程 `fusion/run.sh test`：75 + 13 + 11 = 99 项全部通过。
- 公开数据和权重的下载地址抽查过，都有效。

从 GitHub 重新克隆到全新目录，不用旧环境，只按 [RESUME.md](RESUME.md) 操作（2026-12-25）：

- `setup`、`build`、`sim-assets` 都成功。全量测试 652 项通过，12 项跳过（没装可选环境），4 项已知缺陷，0 失败。原离线流程 99 项全部通过。
- 克隆内容与云端工作目录逐文件一致。
- 备份分支（材料提交 `104a122`）3954 个文件的校验和全部一致，旧分支包能取出全部 14 个引用。
- 备份分支的 ZIP 从公开链接下载正常，约 35 MB，压缩包自检通过。

## 6. 隐私、密钥与许可

- 材料里的每个文本文件都扫描过：没有 API Key、Token、密码、私钥、个人邮箱和对话转录；命中的文件已剔除或去掉相应内容。
- 没有上传模型权重、公开数据集和私有采集数据。
- 材料里的脚本和结果沿用本仓库的 Apache-2.0。个别结果由 GrandTour（CC BY-SA 4.0）算出，署名见 [NOTICE](NOTICE)。
