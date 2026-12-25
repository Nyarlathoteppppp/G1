cd "$1"; python3 -I scripts/lo_mc_up.py; P=venv310/bin/python
( timeout 14 $P scripts/qos_probe.py lo 0 8 "sport RPC" 2>/dev/null | sed -E 's/Deadline\([^)]*\)|DurabilityService\(.*samples_per_instance=-1\) |Liveliness[^ ]*|ResourceLimits.*//g' ) & sleep .5
( timeout 7 $P scripts/mock_sport.py 0 lo 5 >/dev/null 2>&1 ) & sleep 1.5; timeout 5 cpp/loco --network_interface=lo --get_fsm_id 2>&1 | tail -1; wait
