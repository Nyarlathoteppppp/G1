export OMP_NUM_THREADS=1; P="/home/user/venvs/rt/bin/python -I ../bench.py"
$P replay sim office --camera forward --max-time 45 --port 8851 --hold 1 > bench_of.log 2>&1
$P replay grandtour /home/user/data/grandtour/2024-11-11-16-14-23 --camera hdr_front --max-time 40 --port 8852 --hold 1 > bench_gt.log 2>&1
$P big > bench_big.log 2>&1
echo done >> bench_big.log
