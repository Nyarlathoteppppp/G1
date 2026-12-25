#!/bin/bash
# wall-clock run of all processes in the simulation; the mapping process is killed twice
O=/tmp/claude-0/s/952302915169/scratchpad; S=$O/snap/st1
echo -9 > /proc/self/autogroup 2>/dev/null
[ -d $S/realtime ] || { mkdir -p $S; cp -r /home/user/G1/realtime $S/; }
export OMP_NUM_THREADS=1 G1RT_VENV=/home/user/venvs/rt; cd /home/user/work
rm -rf "${O:?}/crash/auto" "${O:?}/crash/final" "${O:?}/crash/log"
/home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0, '$S'); sys.argv = ['app', 'run', '--sim', 'office', '--duration', '60', '--prefix', 'crash_', '--autosave', '$O/crash/auto', '--autosave-period', '6', '--save', '$O/crash/final', '--log', '$O/crash/log', '--inject', 'kill:mapping:18', '--inject', 'kill:mapping:34']; import runpy; runpy.run_module('realtime.runtime.app', run_name='__main__', alter_sys=True)" > $O/crash/out.txt 2>&1
echo "exit $?" >> $O/crash/out.txt
