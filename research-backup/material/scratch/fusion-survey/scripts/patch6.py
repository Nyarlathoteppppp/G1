N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y):
    global s
    assert s.count(x)==1,(s.count(x),x[:90]); s=s.replace(x,y)
sub('1、5、6 对应 R3LIVE/R3LIVE++ 的模型，2~4 是它们没有做的部分 [推断，未验证]。','第 1、5 步对应 R3LIVE++ 与 R3LIVE 的模型；第 2、3、4、6 步是它们没有做的部分，阈值为设计起点 [推断，未验证]。')
sub('④ M3DGR 验证 D435i 卷帘与曝光修正。','④ M3DGR 验证 D435i 着色（它的话题清单里没有曝光元数据，测不了曝光修正）。')
sub('| **HR²-KILO** | **G1** | MID-360、关节；**无相机** | 首尾 |','| **HR²-KILO** | **G1** | MID-360、关节；**无相机** | 首尾（KILVO 论文只用它评 Z 轴误差） |')
open(N,'w').write(s);print('ok',len(s.encode()))
