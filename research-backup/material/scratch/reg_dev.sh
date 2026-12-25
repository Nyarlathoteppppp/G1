O=/tmp/claude-0/s/952302915169/scratchpad; V="$1"; T=$2; P=""; for kv in ${V//,/ }; do P="$P --set $kv"; done
for m in 2024-11-11-16-14-23 2024-11-18-17-13-09 2024-11-02-21-12-51; do echo "$O/dev.sh $O/rd_${T}_$m.txt realtime.benchmarks.lio_grandtour /home/user/data/grandtour/$m $P"; done > $O/reg_dev_$T.list
for b in spin run short_corridor; do echo "$O/dev.sh $O/rd_${T}_$b.txt realtime.benchmarks.lio_bag /home/user/data/hr2kilo/$b.bag $P"; done >> $O/reg_dev_$T.list
xargs -P 2 -I{} bash -c "{}" < $O/reg_dev_$T.list
