import importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("tp", "/home/user/G1/realtime/tests/test_people.py"); T = importlib.util.module_from_spec(spec); spec.loader.exec_module(T)
print("one plan: distance, speed, offset, creep -> command, predicted gap from the centre")
for d, v, off, cr in [(2.4, 1.2, 0, 0), (2.6, 1.2, 0, 0), (2.8, 1.2, 0, 0), (3.2, 1.2, 0, 0), (2.6, 1.2, .2, 0), (2.6, 1.2, -.3, 0), (2.0, 1.0, 0, -.08), (2.4, 1.0, 0, -.08), (2.4, 1.0, 0, .08), (2.8, 1.0, 0, .08), (2.8, 1.0, 0, -.08)]:
    r, gap = T.meet((d, off), (-v, 0.0), cr); print(d, v, off, cr, "->", np.round(r.command, 2), round(float(gap), 3))
