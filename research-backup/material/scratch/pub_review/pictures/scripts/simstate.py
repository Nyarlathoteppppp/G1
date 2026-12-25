import numpy as np
rec=np.load('/tmp/claude-0/s/952302915169/scratchpad/show/find0.npy',allow_pickle=True)[0]
S=rec['states']; r=rec['report']
t=np.array([s['t'] for s in S]); q=np.array([s['q'][:3] for s in S])
se=[str(s['search']) for s in S]
prev=None
for a,b,m in zip(t,se,[s['mode'] for s in S]):
    if b!=prev: print(round(a,2),b,m); prev=b
print('search start', [round(a,2) for a,b in zip(t,se) if b!='None'][:1])
print({k:r[k] for k in ('time_s','path_m','collisions','min_clearance_m','goal_distance_m')}, r['search']['duration_s'], r['search']['error_m'], r['search']['robot_to_thing_m'])
# path near the table
np.save('/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/simpath.npy', np.c_[t,q])
print('path at x 3..6 y>1:', [(round(a,1),round(x,2),round(y,2)) for a,(x,y,z) in list(zip(t,q))[::20] if y>1.0])
print('final robot', q[-1], 'start', q[0])
