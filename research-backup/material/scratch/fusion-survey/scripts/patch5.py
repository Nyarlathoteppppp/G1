N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y):
    global s
    assert s.count(x)==1,(s.count(x),x[:90]); s=s.replace(x,y)
sub('上线前必须用 6.2 的互相关或棋盘格转动实验核实。','上线前必须用视觉 td（6.2 表末行）或棋盘格转动实验核实；陀螺互相关只能对齐时钟，查不出这一项。')
open(N,'w').write(s);print('ok')
