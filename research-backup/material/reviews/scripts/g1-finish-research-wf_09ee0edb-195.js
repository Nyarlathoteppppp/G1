export const meta = {
  name: 'g1-finish-research',
  description: '续完被额度中断的审查与查重，汇总成正式文档，并对关键结论做对抗复核',
  phases: [
    { title: 'Synthesize', detail: '审查报告、LingBot 分析、创新点查重三份正式文档' },
    { title: 'Refute', detail: '独立复核关键结论并直接改正文档' },
  ],
}

const COMMON = `
你在宇树 G1 实时建图与导航项目里负责一份文档。仓库 /home/user/G1，分支 claude/g1-realtime-navigation。CLAUDE.md 的任务书只是背景，第 2 节硬性规则必须遵守。
【续跑】上一轮调研被额度中断。已完成的六份笔记的要点在 /home/user/work/digest.json（summary、key_findings、open_questions），全文在 docs/realtime/notes/*.md。不要重做已有结论的实验和检索，只补缺口。额度可能再次耗尽：先写出可用的初稿并保存，再逐节完善；笔记很长，先 grep 标题再读需要的小节。
【协作】只写任务里列出的文件，其他文件只读；不要 git commit/push/checkout/stash；临时文件放 /home/user/work/<你的任务名>/。机器 4 核、15 GB 内存、多人共享，重活加 nice -n 10、最多 1 个线程。
【文风】中文，平实、直接、可核对；先结论后依据；多用表格；不写套话、口号和空泛评价；不写"本文将"。每个数字注明来源：仿真 / 合成数据 / 公开数据集 / 本机 CPU / 论文声称 / 推算。没核实的写"待实机核实"或"未找到"。不得把仿真当真机。代码引用写 路径:行号。读者是要继续开发这个系统的工程师。
【项目现状】realtime/ 已实现：因果 LIO（_core.Lio）、彩色体素融合（_core.ColorMap）、滚动局部图与可通行性（_core.LocalMap）、规划（navigation/navigator.py）、回环与重定位（mapping/backend.py）、安全监督器（safety/supervisor.py）、过期预测重锚定（navigation/reanchor.py）、G1 仿真闭环（simulation/）。实测数字见 research-log.md 与 STATUS.md。
`
const RESULT = {
  type: 'object',
  properties: {
    summary: { type: 'string' },
    files: { type: 'array', items: { type: 'string' } },
    key_claims: { type: 'array', items: { type: 'object', properties: { claim: { type: 'string' }, evidence: { type: 'string' }, confidence: { type: 'string', enum: ['confirmed_by_experiment', 'confirmed_by_source', 'claimed_by_paper', 'inferred'] } }, required: ['claim', 'evidence', 'confidence'] } },
    actions_for_realtime: { type: 'array', items: { type: 'string' }, description: '对 realtime/ 实现的具体改进建议，按价值排序，写清改哪里、为什么、怎样验证' },
    open: { type: 'array', items: { type: 'string' } },
  },
  required: ['summary', 'files', 'key_claims', 'actions_for_realtime', 'open'],
}

const AUDIT = `${COMMON}
【任务名 audit】可写：docs/realtime/notes/audit-lidar.md、SYSTEM_AUDIT.md。
1. audit-lidar.md 目前只有"原始实验流水"（E1 起），结论速览为空。先读完它和 fusion/lidar/ 源码，补齐 §0 结论速览、逐条问题清单（位置、现象、影响、根因、建议、证据编号），把流水整理成附录；流水里写明"待做"且对结论关键的实验才补做，否则列为未完成。
2. 写根目录 SYSTEM_AUDIT.md（这是对用户的正式交付物 1，约 250–400 行）：
   - 一页结论；系统全流程（传感器 → 数据 → 定位 → 重建 → 配准 → 着色 → 导航）的数据流图（mermaid 或 ASCII）与每步的在线/离线属性；
   - 任务书"一、"列出的 9 条已知情况逐条核实：属实 / 部分属实 / 不属实、根因、证据；
   - 问题清单，按 架构 / 数学 / 重复计算 / 时间同步 / 坐标系 / 性能 分类，标严重度，给出位置与修正方向，并注明新的 realtime/ 是否已经解决（要去读 realtime/ 对应源码核对，不要想当然）；
   - 做得对、应当保留的部分；性能基线表；测试基线（99 项通过）；复现命令。
3. actions_for_realtime：流水 E9–E13 发现法向噪声产生伪信息、无特征走廊里 25% 内点判据不报警等。请对照 realtime/cpp/src/lio.cpp 说明我们的实现是否有同样风险，给出具体改法与验证方法。`

const LINGBOT = `${COMMON}
【任务名 lingbot】可写：docs/realtime/lingbot-analysis.md。
依据 docs/realtime/notes/{lingbot-navi-source,lingbot-ecosystem,deployment-latency,audit-fusion-nav}.md 与源码 /home/user/robbyant/*，写正式的 LingBot 技术调研与适配分析（交付物 2，约 250–400 行）：
- 用户说的"蚂蚁最新 RGB 无图导航模型"究竟是哪一个，与 Map 2.0、Map2SLAM、LHNav 等的区别（一张对照表：输入、输出、是否米制、是否需要位姿/深度、许可证、公开了什么、没公开什么）；
- 任务书"二、"的 12 个问题逐条回答：一句话结论 + 依据（源码行号或论文表格）+ 对 G1 的含义；
- 模型的精确接口：全局模型与局部规划器的输入输出张量、单位、坐标系、时间假设；输出是动作 / 路径点 / 局部轨迹中的哪一种，怎样转换成 G1 可执行的速度目标；
- 延迟与资源：官方数字、我们的测量、各平台推算，分清来源；
- 从仿真到 G1 真机缺少的组件清单，以及 realtime/ 中对应的补齐方式（已实现 / 正在实现 / 未做，去读代码核对）；
- 任务书"四、"的方案 A/B/C/D 对比（硬件、延迟、失效后果、成熟度、我们的取舍），给出推荐的混合方案与理由；
- 推荐的接入方式：雷达位姿 + 雷达深度聚合成单块记忆、特征抽取频率、版本化双缓冲、到达复核、被拦截时的反馈。
注意：真实模型的接入实验由另外两名同事进行中（realtime/vision、realtime/semantic_memory），他们的数字以后再补，留出明确的"待补"位置，不要编造。`

const NOVELTY = `${COMMON}
【任务名 novelty】可写：docs/realtime/notes/novelty-search.md、RESEARCH_IDEAS.md。
novelty-search.md 已有大量原始证据（C1–C10、自查实验 E-P1/E-P1b/E-P2、补充检索），但结论速览为空。
1. 整理出 §0 结论速览：每个候选方向 → 最接近的已有工作（作者、年份、出处、链接）→ 确切差别 → 结论（已被做完 / 有窄缝 / 可做）。缺的关键检索用 WebSearch 补，最多十几次，重点补 2025–2026 年的工作。另外新增两个候选并查重：
   (a) 法向与测距噪声在点到面配准中产生"伪信息"，使退化检测失灵，用无量纲比值 H/B 做噪声感知的退化判据（先查 Hatleskog & Alexis 的 Probabilistic Degeneracy Detection、X-ICP、Informed Constrained Aligned 等，很可能已被覆盖，如实写）；
   (b) 异步慢模型输出的"有效性证书"：用雷达惯性里程计的位姿协方差、观测年龄、动态障碍速度上界和当前自由空间，给出旧预测在当前时刻仍可安全跟随的充分条件，并反推允许的最大速度 v(τ)。对照 2025–2026 年的实时动作分块、异步 VLA、延迟补偿、安全滤波（CBF）、reachability 类工作，写清数学上的增量在哪里。
2. 写根目录 RESEARCH_IDEAS.md（交付物 13，约 200–350 行）：
   - 排序后的 3–4 个主推问题，每个给出：问题定义、与最接近工作的确切差别、数学模型（写出公式与假设）、可证伪的假设、对照与消融实验设计（用我们现有的代码、GrandTour / HR²-KILO 公开数据和 G1 仿真能做到哪一步，哪些必须真机）、所需算力与时间、风险、投稿方向（ICRA / IROS / RA-L / T-RO）与诚实的成功率判断；
   - 放弃的方向及原因（尤其是"堆叠已有模块"的）；
   - 已经得到的相关证据（正负结果，见 research-log.md 第 7–15 条与自查实验），标明仿真还是真实数据。
不要夸大；已有人做过的就直说。`

phase('Synthesize')
const run = (key, prompt) => agent(prompt, { label: `doc:${key}`, phase: 'Synthesize', effort: 'high', schema: RESULT })
const [audit, lingbot, novelty] = await parallel([() => run('audit', AUDIT), () => run('lingbot', LINGBOT), () => run('novelty', NOVELTY)])

phase('Refute')
const VERDICT = {
  type: 'object',
  properties: {
    summary: { type: 'string' },
    verdicts: { type: 'array', items: { type: 'object', properties: { claim: { type: 'string' }, verdict: { type: 'string', enum: ['confirmed', 'refuted', 'weakened', 'unverifiable'] }, how: { type: 'string' }, correction: { type: 'string' } }, required: ['claim', 'verdict', 'how'] } },
    files_changed: { type: 'array', items: { type: 'string' } },
  },
  required: ['summary', 'verdicts', 'files_changed'],
}
const verdict = await agent(`${COMMON}
【任务名 refute】你是独立的对抗复核者。可写：docs/realtime/notes/refute.md，以及对 SYSTEM_AUDIT.md、docs/realtime/lingbot-analysis.md、RESEARCH_IDEAS.md 的更正。
下面是三份文档的关键结论，以及上一轮六份笔记的要点（/home/user/work/digest.json）。
${JSON.stringify({ audit, lingbot, novelty }).slice(0, 30000)}
从中挑出最影响设计决策的 25 条左右，尝试证伪：亲自去读源码行、复算公式、重跑小实验、核对论文或官方页面，不要只看它引用的文字。重点怀疑：
- 接口与单位（SetVelocity 的 duration 语义、IMU 单位、点时间单位、8.7 ms 时间偏移的符号、外参方向、G1 相机俯角）；
- LingBot-Navi 的接口、性能与"能不能"的结论；局部规划器的时间间隔、输出坐标系；
- 数字的条件是否被省略（子集/全集、平台、精度）；
- 查重结论里"未找到"是否只是检索不足；最接近工作的差别是否写准；
- 审查报告里"realtime/ 已解决"的说法是否属实。
每条给出 confirmed / refuted / weakened / unverifiable、核查方法与更正；发现错误直接改三份文档并在文档里保持口径一致，过程写进 refute.md。`, { label: 'refute', phase: 'Refute', effort: 'high', schema: VERDICT })
return { audit, lingbot, novelty, verdict }