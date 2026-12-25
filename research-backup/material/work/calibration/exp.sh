#!/bin/bash
# exp.sh exp camera [extra]
export OMP_NUM_THREADS=1; cd /home/user/G1; W=/home/user/work/calibration; e=$1; c=$2; shift 2
nice -n 10 /home/user/venvs/rt/bin/python -I -m realtime.benchmarks.calibration_grandtour $e /home/user/data/grandtour/2024-11-11-16-14-23 --camera $c --cache $W/cache --out ${OUT:-$W/results.jsonl} "$@"
