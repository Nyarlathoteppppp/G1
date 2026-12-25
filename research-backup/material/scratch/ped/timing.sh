#!/bin/bash
# timing.sh: builds a copy of the planner that reports the first pass (clearance) and the number of judged commands (admissible), then the clean one again
O=/tmp/claude-0/s/952302915169/scratchpad; P=/home/user/G1/realtime/cpp/src/planner.cpp; cp $P $O/ped/planner_clean.cpp
python3 - <<'P'
p="/home/user/G1/realtime/cpp/src/planner.cpp"; s=open(p).read()
s=s.replace('''  // The best command is found without working out the rest: no command can be better than its bound.
''','''  const double first_ms = ms_since(t0); int judged = 0;
''')
s=s.replace("      const double enough = c.explain","      ++judged;\n      const double enough = c.explain")
s=s.replace("  best.ms = ms_since(t0);\n  return best;\n}\n\n}  // namespace","  best.ms = ms_since(t0); best.clearance = first_ms; best.admissible = judged;\n  return best;\n}\n\n}  // namespace")
open(p,"w").write(s)
P
(cd /home/user/build/g1rt && ninja 2>&1 | grep -i error); bash $O/wt_run.sh /home/user/G1 $O/ped/split.py; cp $O/ped/planner_clean.cpp $P; (cd /home/user/build/g1rt && ninja 2>&1 | tail -1)
