# run.sh <name> <seconds> <domain> [mock args]; hook: function mid is sourced from $HOOK with adapter pid in $AP
W=/home/user/work/g1_adapter_review; P="/home/user/venvs/g1_adapter/bin/python -I"; N=$1; T=$2; D=$3; shift 3
export OMP_NUM_THREADS=1 G1_ADAPTER_LIVE=I-ACCEPT-THAT-THE-ROBOT-MOVES; cd /
printf '[[robot]]\nname="mock"\nhostname="%s"\nmode_machine=5\n' "$(hostname)" > $W/robots.toml
$P -m realtime.g1_adapter.mock_robot --domain $D --seconds $((T+6)) --report $W/run/$N.mock.json "$@" > $W/run/$N.mock.log 2>&1 &
sleep 2
A="$P -m realtime.g1_adapter --mock --domain $D --prefix rv_${N}_ --live --robots $W/robots.toml --log $W/run/$N.jsonl"
$A --duration $((T+2)) > $W/run/$N.adapter.log 2>&1 & AP=$!
$P /home/user/work/g1_adapter/bench.py rv_${N}_ $T $W/run/$N.bench.json > $W/run/$N.bench.log 2>&1 & BP=$!
[ -n "$HOOK" ] && eval "$HOOK"
wait; rm -f /dev/shm/rv_${N}_* 
