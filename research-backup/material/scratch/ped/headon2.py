import importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("tp", "/home/user/G1/realtime/tests/test_people.py"); T = importlib.util.module_from_spec(spec); spec.loader.exec_module(T)
for d in (1.0, 1.2, 1.4, 1.5, 1.6, 1.8, 2.0):
    r, gap = T.meet((d, .05), (-1.2, 0.0)); print(d, "->", np.round(r.command, 2), round(float(gap), 3), "contact in", round(r.time_to_contact, 2))
