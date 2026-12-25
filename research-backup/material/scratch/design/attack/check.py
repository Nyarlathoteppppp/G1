"""The prototypes with the new parts switched off must do what the old planner does; time of the planner."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, numpy as np, time
for scene, seed in (("crossing", 3017), ("crowd", 3066)):
    for spec in ("old", "mine", "eng", "design", "draft"):
        t = time.time(); print(scene, lab.show(lab.run(scene, spec, seed, max_time=90)), f"wall {time.time()-t:.1f}", flush=True)
