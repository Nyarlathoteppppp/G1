# sens.sh SNAPSHOT MISSION N "k=v,k=v" TAG: spread of the trajectory error under changes of one parameter by parts per million
O=/tmp/claude-0/s/952302915169/scratchpad; N=$1; M=$2; C=$3; V="$4"; T=$5; P=""; for kv in ${V//,/ }; do P="$P --set $kv"; done
rm -f $O/sn_${T}_*.txt
for i in $(seq 1 $C); do echo "$O/snap.sh $N $O/sn_${T}_$i.txt realtime.benchmarks.lio_grandtour /home/user/data/grandtour/$M $P --set huber=$(python3 -c "print(1.5*(1+$i*1e-6))")"; done | xargs -P ${6:-4} -I{} bash -c "{}"
python3 - "$O" "$T" "$C" <<'PY'
import sys,json,statistics as s
O,T,C=sys.argv[1],sys.argv[2],int(sys.argv[3]); a=[]; ms=[]
for i in range(1,C+1):
    try: d=json.loads(open(f'{O}/sn_{T}_{i}.txt').readline()); a.append(d['ate_rmse_m']); ms.append(d['ms_p95'])
    except Exception as e: a.append(float('nan'))
b=sorted(a); print(T,'median',round(s.median(b),4),'max',max(b),'>5cm',sum(x>0.05 for x in b),'>20cm',sum(x>0.2 for x in b),'of',len(b),'| p95 ms',round(s.median(ms),2),'|',a)
PY
