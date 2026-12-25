import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab
for spec in sys.argv[3].split("|"):
    for s in map(int, sys.argv[2].split(",")): print(sys.argv[1], lab.show(lab.run(sys.argv[1], spec, seed=s, max_time=75)), flush=True)
