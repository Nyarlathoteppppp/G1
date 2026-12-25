cd /home/user/work/calibration
OUT=$PWD/stream3.jsonl ./exp.sh stream $1 --length 60
./exp.sh fusion $1 --start 80 --length 30 --estimate $2 $3 $4 $5 $6 $7 $8
./exp.sh cost $1 --start 40 --length 40
