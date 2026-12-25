from realtime.sensors.bag import BagReplay
import numpy as np
b = BagReplay("/home/user/data/hr2kilo/run.bag"); n = 0
for e in b.events(("joints",), 0, 0.02):
    j = e.data; print(e.topic, round(e.recorded % 1000, 4), round(j.t % 1000, 4), len(j.name), j.name[:32], j.position.shape, np.round(j.position[:12], 2), np.round(j.velocity[:6], 2), np.round(j.effort[:12], 1)); n += 1
    if n > 3: break
print(BagReplay("/home/user/data/hr2kilo/short_corridor.bag").info)
