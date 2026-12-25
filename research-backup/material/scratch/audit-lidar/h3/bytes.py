import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *
S=surfel(); n=1500000; X=(np.stack(np.unravel_index(np.arange(n),(120,125,100)),1)+.5).astype('f8')
if sys.argv[1]=='map': m=S.Map(.18); X*=.18; r=rss_mb(); m.add(X); print(f'LocalMap: {m.count()} cells, {1e6*(rss_mb()-r)/m.count():.0f} bytes/cell')
else:
    m=S.Aggregate(.025); X=np.c_[X*.025,np.zeros(n)]; r=rss_mb(); m.add(X,0); print(f'Aggregate: {m.count()} voxels, {1e6*(rss_mb()-r)/m.count():.0f} bytes/voxel (+ buckets reserved up front)')
