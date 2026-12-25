O=/tmp/claude-0/s/952302915169/scratchpad; cd $O
V="none=p_turn:0,w_change:0 t05c3 t05c6=w_change:6 t10c6=p_turn:0.1,w_change:6"
run() { bash $O/wt_run.sh $O/snap/turn3 $O/ped/todo.py $O/ped/v7 $1 $2 $3 2 $V; }
run conflict 5100 10; run returns 5100 6; run crossing 1000 40; run conflict 5110 14; run passage 5100 20; run returns 5106 6; run crowd 5100 12
