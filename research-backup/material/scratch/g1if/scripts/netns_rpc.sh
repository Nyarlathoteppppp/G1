cd "$1"; python3 -I scripts/lo_mc_up.py; PY=venv310/bin/python
echo "### official C++ g1_loco_client <-> python mock (domain 0, private netns)"
(timeout 25 $PY scripts/mock_sport.py 0 lo 14 > log/mock.out 2>&1) & sleep 1.5
for a in "--get_fsm_id" "--set_fsm_id=500" "--get_fsm_id" "--set_velocity=0.3 0 0.1 0.5" "--move=0.2 0 0" "--stop_move"; do n=${a%% *}; timeout 8 cpp/loco --network_interface=lo "$a" 2>&1 | grep -vE "^$" | tail -2 | tr '\n' ' '; echo " <= $a"; done; wait; grep -v "server\|Server" log/mock.out | cut -c1-150
echo "### no server"; timeout 20 $PY scripts/loco_fail.py no_server 0.3 5
echo "### slow server: handler takes 600 ms, client timeout 0.2 s"
(timeout 25 $PY scripts/mock_sport.py 0 lo 12 600 > log/mock2.out 2>&1) & sleep 1.5; timeout 20 $PY -c "
import runpy,sys
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
" ; timeout 6 cpp/loco --network_interface=lo --set_fsm_id=500 > /dev/null 2>&1; timeout 20 $PY scripts/loco_fail.py slow_server 0.2 8; wait
echo "### C++ client, no server"; ( time timeout 20 cpp/loco --network_interface=lo --get_fsm_id ) 2>&1 | grep -vE "^$|user|sys" | tail -4
