# RESUME · 断点恢复说明

写给没有任何历史对话的人或 AI。只靠 GitHub 仓库和备份 Release 就能接着做。

## 0. 先确认可以恢复

[STATUS.md](STATUS.md) 里写着 `研究状态：PAUSED` 时，**只有用户本人明确说“恢复研究”才能往下做**。定时任务、通知、没做完的待办都不算。得到指令后：把那一行改成 `ACTIVE`，写上日期，提交，然后继续。

推荐用户这样下指令：

> 恢复 G1 科研。仓库 Nyarlathoteppppp/G1，分支 claude/g1-realtime-navigation。先读 RESUME.md，把 STATUS.md 的 PAUSED 改成 ACTIVE，按 RESUME.md 重建环境并跑通测试，然后从 NEXT_STEPS.md 第 1 项继续。不要重复已有实验；有成果就提交并推送。

## 1. 读什么

1. [CLAUDE.md](CLAUDE.md)：研究目标原文（第 4 节）和硬性规则（第 2 节）。规则里最要紧的：不改 `main`，不强推，不向真机发指令，不把仿真说成真机，不上传权重和私有数据。
2. [STATUS.md](STATUS.md)：做到哪、有哪些可信结论和已知缺陷。
3. [NEXT_STEPS.md](NEXT_STEPS.md)：接下来做什么。
4. [RESEARCH_LOG.md](RESEARCH_LOG.md)：研究历程的摘要。逐条原始记录在 [research-log.md](research-log.md)，需要哪条看哪条。
5. 做行人规划前必读：[people-review-interrupted.md](docs/realtime/notes/people-review-interrupted.md)、[checkpoint-2026-12-25.md](docs/realtime/notes/checkpoint-2026-12-25.md)、[people-literature.md](docs/realtime/notes/people-literature.md)。

不需要通读仓库。架构在 [ARCHITECTURE.md](ARCHITECTURE.md)，数字在 [BENCHMARKS.md](BENCHMARKS.md)，研究方向在 [RESEARCH_IDEAS.md](RESEARCH_IDEAS.md)。

## 2. 重建环境

Ubuntu 24.04，4 核、15 GB 内存、没有 GPU 就够。约 10 分钟，约 700 MB 磁盘。

```bash
git clone https://github.com/Nyarlathoteppppp/G1 && cd G1
git checkout claude/g1-realtime-navigation
sudo apt install -y git cmake make g++ libeigen3-dev ffmpeg      # uv 见 https://docs.astral.sh/uv/
bash realtime/run.sh setup         # Python 3.12 环境，装在 realtime/.venv
bash realtime/run.sh build         # C++ 核心，4 核约 3 分钟
bash realtime/run.sh sim-assets    # 宇树公开的 G1 模型与行走策略，仅仿真用
bash realtime/run.sh test          # 全量测试，4 核约 4 分钟；缺少可选环境的会跳过
cd fusion && bash run.sh test      # 原离线流程，不能被改坏
```

看一眼整个系统：`bash realtime/run.sh sim office`，打开 `http://127.0.0.1:8765`。

用到时再装的部分（准确版本在 Release 材料的 `material/env/*.txt`）：

| 需要做什么 | 怎么装 |
| --- | --- |
| 适配层测试、DDS 整链路 | [g1-adapter.md](docs/realtime/g1-adapter.md) 第 2 节，之后 `export G1_DDS_PYTHON=…/bin/python` |
| 真实 LingBot 局部规划器 | 克隆 `Robbyant/lingbot-navi` 提交 `3036732`，权重用 `python fusion/prepare_local.py --download --out DIR`，之后设 `LINGBOT_NAVI_SOURCE`、`LINGBOT_NAVI_WEIGHTS`；见 [lingbot-local-bridge.md](docs/realtime/notes/lingbot-local-bridge.md) |
| 真实开放词表检测 | Hugging Face `google/owlv2-base-patch16-ensemble`，装有 PyTorch、Transformers 的环境 |
| 关节运动学对照测试 | 克隆 `unitreerobotics/unitree_ros`，`export G1_DESCRIPTION=…/robots/g1_description` |
| 真实数据评测 | [datasets.md](docs/realtime/datasets.md)；共约 18 GB，按需下载，校验和在 `material/env/data_sha256.txt` |

## 3. 用备份 Release

在仓库的 Releases 页找最新的 `research-backup-*`（标着 Pre-release，是科研快照，不是软件版本）。附件 ZIP 里：

| 目录 | 内容 |
| --- | --- |
| `source/` | 打标签时的完整源码 |
| `git/G1-all.bundle` | 全部本地分支和悬空提交，包括合入前的旧版本 |
| `material/scratch/`、`material/work/` | 没进仓库的实验脚本、原始结果和笔记。脚本里的路径是旧机器的，重跑前要改 |
| `material/reviews/` | 各次独立审查和调研的结论原文 |
| `material/env/` | 各 Python 环境的包版本、第三方仓库的地址与提交、公开数据的校验和 |
| `NOT_IN_BACKUP.tsv` | 没有备份的文件逐项列表，含大小、原因、取回方法 |
| `SHA256SUMS` | 每个文件的校验和 |

```bash
unzip G1-research-snapshot-*.zip -d snapshot && cd snapshot/G1-research-snapshot && sha256sum -c SHA256SUMS --quiet
git clone git/G1-all.bundle old-branches          # 只在要翻旧版本时用
```

常用的几批脚本（都在 `material/scratch/`）：

| 路径 | 用途 |
| --- | --- |
| `ped/` | 行人规划的全部试验：`full.py` 汇总全身仿真，`fresh.sh`、`freshshow.py` 是准备好、还没跑过的新种子对照，`scan8.py`、`turngrid.py`、`stands.py`、`emerges.py` 是平面和跟踪试验 |
| `review3/` | 中断的独立审查：四份输出和脚本 |
| `final/` | 正式评测的排队脚本 `queue.py`、汇总 `table.py`、r1 和 r2 的原始结果 |
| `full/lanes4.sh` | 4 核上分组并行跑全量测试，约 3 分钟 |

## 4. 从哪里开始

[NEXT_STEPS.md](NEXT_STEPS.md) 第 1 项第 1 条：修步速记忆。有现成的失败测试：

```bash
bash realtime/run.sh test -k "slows_down_little_by_little or somebody_walked_when_he_turns_round"
```

现在显示 `4 xfailed`。改好 `Gaits.update` 后，`strict` 会让它们报错，这时去掉 `known_defect` 标记。

## 5. 容易出错的地方

- 所有推送只到 `claude/g1-realtime-navigation`。`main` 由仓库所有者更新过，更新它要用户再次同意（[NEXT_STEPS.md](NEXT_STEPS.md) 第 3 项）。
- 种子 1000–1039 和场景的默认起点都用来调试过，不能出正式数字。正式评测从 3000 起。
- 审查记录里的数字是中间结果，没有第二人复核，引用前先复现。
- 其余踩过的坑在 [checkpoint-2026-12-25.md](docs/realtime/notes/checkpoint-2026-12-25.md) 第 5 节。
