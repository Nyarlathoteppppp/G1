# how often a request right after a crash of the model is lost.  race.sh ROOT N
O=/tmp/claude-0/s/952302915169/scratchpad; ok=0; bad=0
for i in $(seq $2); do if bash $O/wt_test.sh $1 realtime/tests/test_remote_model.py -k errors_of_the_model 2>&1 | grep -q "1 passed"; then ok=$((ok+1)); else bad=$((bad+1)); fi; done; echo "$1: $ok passed, $bad failed"
