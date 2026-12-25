import sys, numpy as np, importlib.util
import realtime.tests.test_people as T
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
speed, seed, spec = float(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
low, q, said = T.meeting(lambda t, seen: (np.array([5.5 - speed * t, 0.0]), np.array([-speed, 0.0])), (0.0, 0.0, 0.0), (6.0, 0.0), 6.5 / speed, walking=0.0, noise=0.025, seed=seed, config=V.make("" if spec == "-" else spec)())
print(low, q)
for k, c in enumerate(said): print(f"{0.1*k:.1f} person at {5.5-speed*0.1*k:.2f}: {c.round(2)}", end="\n" if k % 3 == 2 else "   ")
