export OMP_NUM_THREADS=2 OMP_WAIT_POLICY=PASSIVE KMP_BLOCKTIME=0 MALLOC_ARENA_MAX=2; cd /home/user/work/semantic_memory
P=/home/user/venvs/semantic_memory/bin/python
nice -n 10 $P -I src/probe2.py encode && nice -n 10 $P -I src/probe2.py
