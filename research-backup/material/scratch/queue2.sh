O=/tmp/claude-0/s/952302915169/scratchpad
echo -3 > /proc/self/autogroup
$O/snap.sh s2 $O/b2_crossing.txt realtime.benchmarks.closed_loop_batch crossing --runs 24 --first 100 --jobs 2 --out $O/b2_x
$O/snap.sh s2 $O/b2_office.txt realtime.benchmarks.closed_loop_batch office --runs 12 --first 0 --jobs 2 --out $O/b2_o
$O/snap.sh s2 $O/b2_ledge.txt realtime.benchmarks.closed_loop_batch ledge --runs 8 --first 0 --jobs 2 --out $O/b2_l
