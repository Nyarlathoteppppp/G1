N='/home/user/G1/docs/realtime/notes/fusion-survey.md'
s=open(N).read()
def sub(x,y):
    global s
    assert s.count(x)==1,(s.count(x),x[:90]); s=s.replace(x,y)
sub('这一层没有可行性风险，但论文没有给出单独耗时。','这一层可行性风险低，但论文没有给出单独耗时。')
sub('**另一台设备的复核**：','**其它开源实现的过滤规则**：FAST-LIO2（`src/preprocess.cpp:116,165`）、Faster-LIO（`src/pointcloud_preprocess.cc:61`）、HR²-KILO（`src/preprocess.cpp:113`）、LI-Init（`src/preprocess.cpp:62`）都只看 `tag & 0x30`，不看粘连位；KILVO 与 FAST-LIVO2 的主路径把过滤注释掉了（两者都是 `src/preprocess.cpp`，分别在 164、168 行）；Voxel-SLAM 完全不读 tag。[源码] 饱和处理方面，只有 HR²-KILO 有阈值，且设成了 30 g；KILVO、FAST-LIO2、Faster-LIO、Voxel-SLAM 没有。\n\n**另一台设备的复核**：')
open(N,'w').write(s);print('ok')
