#!/bin/bash
# mutate.sh NAME FILE 'python expression on s' TESTFILE KEYWORD: one change in a copy of its own, the tests have to notice it
O=/tmp/claude-0/s/952302915169/scratchpad; n=$1; d=$O/mut2/w_$n
mkdir -p $d && tar -C /home/user/G1 --exclude=third_party --exclude=__pycache__ -cf - realtime | tar -C $d -xf - && ln -sfn /home/user/G1/realtime/third_party $d/realtime/third_party
python3 -I - "$d/$2" "$3" <<'P' || exit 1
import sys
s=open(sys.argv[1]).read(); t=eval(sys.argv[2])
assert t!=s, "nothing changed"
open(sys.argv[1],"w").write(t)
P
r=$(bash $O/wt_test.sh $d $4 -k "$5" -x 2>&1 | grep -E "^FAILED|passed|failed" | cut -c1-160 | tr '\n' ' ')
echo "$n: $r"
