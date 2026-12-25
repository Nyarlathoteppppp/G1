import re
N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y,c=1):
    global s
    assert s.count(x)==c,(s.count(x),x[:90]); s=s.replace(x,y)
sub('下俯 15~22° 时可覆盖雷达立体角的 22~23% [手册 + 计算]。','相对雷达水平面下俯 15~22° 时可覆盖雷达立体角的 22~23% [手册 + 计算]。')
sub('\n### 2.2 带相机的里程计 / SLAM\n','''
来源：FAST-LIO2 arXiv 2107.06829；Point-LIO DOI 10.1002/aisy.202200459；HR²-KILO DOI 10.1109/LRA.2025.3623002；VoxelMap 2109.07082；VoxelMap++ 2308.02799；Faster-LIO DOI 10.1109/LRA.2022.3152830；iG-LIO DOI 10.1109/LRA.2024.3349915；DLIO 2203.03749；KISS-ICP 2209.15397；GLIM 2407.10344。源码行号见附录 P1、P2、P8、P12、P26。

### 2.2 带相机的里程计 / SLAM
''')
sub('\n### 2.3 稠密融合后端（位姿由外部提供）\n','''
来源：FAST-LIVO2 arXiv 2408.14035；资源受限版 2501.13876；KILVO 2608.05647；R3LIVE 2109.07982；R3LIVE++ 2209.03666；R2LIVE 2102.12400；LVI-SAM 2104.10831；RTAB-Map 2403.06341。源码行号见附录 P3、P4、P7、P8、P10、P12、P26。

### 2.3 稠密融合后端（位姿由外部提供）
''')
sub('\n### 2.4 MID-360 的官方与第三方配置\n','''
来源：nvblox arXiv 2311.00626 与官方耗时页（链接见 P10）；VDBFusion（Sensors 2022，链接见 P26）；GS-LIVO 2501.08672；Gaussian-LIC2 2507.04004；LVI-GS 2411.02703；LIV-GaussMap 2401.14857；LingBot-Map 2.0 2611.36099。

### 2.4 MID-360 的官方与第三方配置
''')
open(N,'w').write(s)
# table sanity: every row in a table has the same number of unescaped pipes
bad=0;L=s.split('\n');code=False;prev=None
for i,l in enumerate(L,1):
    if l.strip().startswith('```'): code=not code
    if code: continue
    t=l.strip()
    if t.startswith('|'):
        n=t.count('|')
        if prev and n!=prev: bad+=1;print('row',i,'pipes',n,'expected',prev,t[:90])
        prev=n if prev is None else prev
    else: prev=None
print('bad rows',bad,'lines',len(L),'bytes',len(s.encode()))
