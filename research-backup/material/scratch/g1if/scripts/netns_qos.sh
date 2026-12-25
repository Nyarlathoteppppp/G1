cd "$1"; python3 -I scripts/lo_mc_up.py
P=venv310/bin/python
( timeout 9 $P scripts/qos_probe.py lo 1 5 "C++ SDK pub" 2>/dev/null ) & sleep .5; timeout 7 cpp/pub lo 1 4 >/dev/null 2>&1; wait
( timeout 9 $P scripts/qos_probe.py lo 1 4 "C++ SDK sub" 2>/dev/null ) & sleep .5; timeout 7 cpp/sub lo 1 4 >/dev/null 2>&1; wait
( timeout 9 $P scripts/qos_probe.py lo 1 4 "py SDK pub" 2>/dev/null ) & sleep .5; timeout 8 $P scripts/dds_pub.py lo 1 100 3 >/dev/null 2>&1; wait
( timeout 9 $P scripts/qos_probe.py lo 1 4 "py SDK sub" 2>/dev/null ) & sleep .5; timeout 8 $P scripts/dds_sub.py lo 1 3 >/dev/null 2>&1; wait
( timeout 14 $P scripts/qos_probe.py lo 1 6 "C++ loco client" 2>/dev/null ) & sleep .5; timeout 12 cpp/loco --network_interface=lo --get_fsm_id >/dev/null 2>&1; wait
