export OMP_NUM_THREADS=1; P="nice -n 10 /home/user/venvs/rt/bin/python -I"; c=$1; cd /home/user/G1
W=/home/user/work/calibration
$P $W/review/knock2.py $c > $W/review/knock2_$c.log 2>&1
$P -m realtime.benchmarks.calibration_grandtour stream /home/user/data/grandtour/2024-11-11-16-14-23 --camera $c --start 40 --length 60 --cache $W/cache --out $W/review/stream4.jsonl > $W/review/s4_$c.log 2>&1
