O=/tmp/claude-0/s/952302915169/scratchpad
for c in "crossing none 0 0 90" "crossing none 0 1 90" "office none 0 0 60" "office none 0 1 60" "crossing adapter_restart 0.8 0 45" "crossing command_loss 4 0 15.5" "ledge none 0 0 60" "corridor none 0 0 60" "crossing none 0 2 90" "crossing none 0 3 90"; do bash $O/wt_run.sh /home/user/G1 $O/track/trace.py $c | head -1; done
