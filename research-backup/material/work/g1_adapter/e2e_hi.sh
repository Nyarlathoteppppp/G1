# usage: e2e.sh <name> <seconds> <live|shadow> [mock args...]
W=/home/user/work/g1_adapter; P="/home/user/venvs/g1_adapter/bin/python -I"; N=$1; T=$2; M=$3; shift 3; D=${DOMAIN:-71}
export OMP_NUM_THREADS=1; mkdir -p $W/run; cd /
printf '[[robot]]\nname="mock"\nhostname="%s"\nmode_machine=5\n' "$(hostname)" > $W/robots.toml
L=""; [ $M = live ] && L="--live --robots $W/robots.toml" && export G1_ADAPTER_LIVE=I-ACCEPT-THAT-THE-ROBOT-MOVES
nice -n -5 $P -m realtime.g1_adapter.mock_robot --domain $D --seconds $((T+6)) --report $W/run/$N.mock.json "$@" > $W/run/$N.mock.log 2>&1 & 
sleep 2
nice -n -5 $P -m realtime.g1_adapter --mock --domain $D --prefix e2e_$N\_ --duration $((T+2)) --log $W/run/$N.jsonl $L > $W/run/$N.adapter.log 2>&1 &
nice -n -5 $P $W/bench.py e2e_$N\_ $T $W/run/$N.bench.json; wait
tail -3 $W/run/$N.adapter.log; tail -2 $W/run/$N.mock.log
