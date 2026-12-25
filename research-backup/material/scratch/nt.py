import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.tests.test_lio import track,recording
for sec in (20.0,30.0):
    for st in ({},{'profile_step':0.0}):
        r=track(recording('niche',sec),legs=False,**st); print(sec,st,'ignored',r['ignored'].mean().round(3),'err',np.abs(r['error']).max().round(3),'used',r['used'],r['profiles'],'sigma max',r['sigma'].max().round(3))
r=track(recording('crowd')); f=int(np.argmax(r['conflict'])); print('crowd',r['conflict'][f:].mean(),np.c_[r['error'][f::20,0],r['sigma'][f::20]].round(2).tolist())
