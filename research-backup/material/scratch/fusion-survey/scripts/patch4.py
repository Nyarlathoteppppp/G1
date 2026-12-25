N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y):
    global s
    assert s.count(x)==1,(s.count(x),x[:90]); s=s.replace(x,y)
sub('6. FAST-LIO2、FAST-LIVO2、KILVO、R3LIVE 的地图在 MID-360 默认配置下都没有内存上限。','6. FAST-LIO2、FAST-LIVO2、KILVO、R3LIVE 的地图在默认配置下都没有实际的内存上限。')
sub('| 定位精度 [论文] | G1 上 KILVO(LI) 0.032 m；Hilti 上 FAST-LIO2 0.138 m |','| 定位精度 [论文] | G1 上 KILVO(LI) 0.032 m（FAST-LIO2 0.204 m）；Hilti 上 FAST-LIO2 0.138 m |')
a=s.index('实现注意：官方代码构造切平面基时除以');b=s.index('\n',a)+1;s=s[:a]+s[b:]
open(N,'w').write(s);print('ok',s.count('\n'))
