import re
p = '/home/user/G1/docs/realtime/notes/lingbot-navi-source.md'
s = open(p, encoding='utf-8').read()
a = '- 规划：目标和当前位姿都乘 `T_prepared_map`，`current_pose` 写成 xyz + xyzw，'
assert s.count(a) == 1
s = s.replace(a, '- 规划：目标和当前位姿都乘 `T_prepared_map`。`current_pose` 必须是**相机位姿**（FLU，camera-to-world），不是机身位姿，写成 xyz + xyzw，')
open(p, 'w', encoding='utf-8').write(s)
cur, bad = None, []
for l in s.split('\n'):
    if l.startswith('|'):
        n = len(re.findall(r'(?<!\\)\|', l))
        if cur is None: cur = n
        elif n != cur: bad.append(l[:60])
    else: cur = None
print('tables ok' if not bad else bad)
summ = open('/dev/stdin', encoding='utf-8').read().strip()
print('summary chars', len(summ))
