O=/tmp/claude-0/s/952302915169/scratchpad; cd $O
V="base turn05=p_turn:0.05 turn15=p_turn:0.15 change3=w_change:3 turn05change3=p_turn:0.05,w_change:3 turn05change15=p_turn:0.05,w_change:1.5"
for first in 5000 5012; do for s in returns conflict; do bash $O/wt_run.sh $O/snap/turn1 $O/ped/todo.py $O/ped/v6 $s $first 12 2 $V; done; done
