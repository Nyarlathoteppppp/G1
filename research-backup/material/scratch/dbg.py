import sys
sys.path.insert(0, "/home/user/G1")
from realtime.tests.test_search import *
print("like cup / cup", like("cup", .8) @ word_vector("cup"), "vase/cup", word_vector("vase") @ word_vector("cup"), "chair/lamp", word_vector("chair") @ word_vector("lamp"))
T, none = make(R_WORLD_CAM), np.zeros(1, np.int64)
for name, box, missing in (("chair", (150, 110, 170, 130), False), ("chair", (20, 110, 60, 130), True), ("lamp", (150, 110, 170, 130), True)):
    m = ObjectMap()
    m.add(0.0, found("chair"), [at(3.0, 0.0)], 0)
    s = Sight(T, K, 16, np.ones((15, 20), bool), np.full((15, 20), 6.0))
    for _ in range(4):
        m.note_missing(none, s, found(name, boxes=[box]))
    print(name, box, m.misses, m.missing, m.far, s.pixels(m.position), s.inside(m.position, np.array([box], float)), s.at(m.position, m.size))
