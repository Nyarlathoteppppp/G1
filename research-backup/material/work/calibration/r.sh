#!/bin/bash
# r.sh script args...
export OMP_NUM_THREADS=1; cd /home/user/G1
exec nice -n 10 /home/user/venvs/rt/bin/python -I "$@"
