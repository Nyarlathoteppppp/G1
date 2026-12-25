p = '/home/user/G1/docs/realtime/notes/lingbot-navi-source.md'
s = open(p, encoding='utf-8').read()
def rep(a, b):
    global s
    n = s.count(a)
    assert n == 1, (n, a[:60])
    s = s.replace(a, b)
rep('论文里换成学习型局部规划器后，成功率掉约 20 个百分点。',
    '论文里同一套系统换成学习型局部规划器后，成功率再掉 11–24 个百分点（Table 3，第 11 节）。')
rep('不依赖。3DGS 只出现在演示的 `_rollout` 和数据渲染工具；GOAT/LingBot 评测用网格 CUDA 渲染；模型只读体素特征',
    '模型不依赖，只读体素特征。评测器依赖：LingBot 数据集的 RGB 由 3DGS 渲染、深度由网格渲染；GOAT 用网格渲染；演示 `_rollout` 也在 3DGS 里跑。所以要在官方 LingBot 评测上复现，需要 3DGS 资产，但真机部署不需要')
rep('`examples/demo.py:246-331`、`data_toolkit/render/`、`data_toolkit/hm3d_render/`；模型输入 `nav/api.py:78-84`',
    '`loop/lingbot/render_worker.py:13-14,24-25`、`loop/goat/run.py:91`、`examples/demo.py:246-331`；模型输入 `nav/api.py:78-84`')
rep('几何 frontier 用仿真深度和位姿 `loop/common/session.py:119-126` |',
    '几何地图用仿真深度和位姿更新 `ctrl:839-849` |')
rep('D435i 也看不到膝盖以上的物体，所以语义记忆会缺大部分目标。',
    '以它的视野，2 m 外只能看到约 0.27 m 以下，桌面、柜子、标牌都不在画面里，语义记忆会缺大部分目标。')
rep('- **相机仰俯动作**：首次探索用 `look_down`（`ctrl:832-833`），真机没有对应接口。',
    '- **相机俯仰动作**：首次探索先执行 `look_down`（`ctrl:832-833`）。G1 URDF 中 D435i 是 `fixed` 关节、固定在躯干上，没有独立俯仰；要俯仰只能靠躯干动作【推断，待实机核实】。')
rep('| 闭环执行 | 既有寻路器执行，也有学习型局部规划器执行；后者 GOAT 全集 SR 40.76%（Map2），比寻路器低约 20 个百分点 |',
    '| 闭环执行 | 两种都测。全集 SR（寻路器 → 学习型局部规划器）：GOAT 仿真几何 63.71→52.92、Map1 60.27→36.61、Map2 61.28→40.76；LingBot 47.76→30.65、42.32→23.93、45.78→26.28。论文注明，学习型执行加重建几何的几组结果，恢复阶段的深度输入有已知问题 |')
# Escape pipes inside table cells so GitHub keeps the columns intact.
lines = s.split('\n'); out = []
for L in lines:
    if L.startswith('|'):
        for t in ('3d_center', '3d_viewpoint', '3d_pose', '3d_trajectory'):
            L = L.replace('<|%s|>' % t, '<\\|%s\\|>' % t)
        L = L.replace('{the described target|the location shown in the image}', '{the described target\\|the location shown in the image}')
    out.append(L)
s = '\n'.join(out)
open(p, 'w', encoding='utf-8').write(s)
rows = [l for l in s.split('\n') if l.startswith('|')]
import re
bad = []
cur = None
for l in s.split('\n'):
    if l.startswith('|'):
        n = len(re.findall(r'(?<!\\)\|', l))
        if cur is None: cur = n
        elif n != cur: bad.append((cur, n, l[:80]))
    else: cur = None
print('rows', len(rows), 'column mismatches', bad)
