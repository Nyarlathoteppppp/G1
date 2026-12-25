O=/tmp/claude-0/s/952302915169/scratchpad; cd $O
V="p00c3=p_turn:0 p05c3 p05c6=w_change:6 p10c3=p_turn:0.1"
run() { bash $O/wt_run.sh $O/snap/turn7 $O/ped/todo.py $O/ped/v8 $1 $2 $3 3 $V; }
run conflict 5100 10; run returns 5100 12; run crossing 1000 24; run conflict 5110 14; run passage 5100 12; run crowd 5100 6; run crossing 1024 16
echo done > $O/ped/v8/done
