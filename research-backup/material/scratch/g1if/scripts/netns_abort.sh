cd "$1"; python3 -I scripts/lo_mc_up.py
for V in venv310 venv312b; do
  (timeout 40 $V/bin/python scripts/mock_sport.py 0 lo 22 > log/mock_$V.out 2>&1) & sleep 1.5; echo "== mock on $V"
  for i in $(seq 1 12); do timeout 8 cpp/loco --network_interface=lo --set_fsm_id=500 > log/c.out 2>&1; rc=$?; echo -n "$rc "; [ $rc -ne 0 ] && cp log/c.out log/abort_$V.out; done; echo; wait; done
echo "== no server at all, 3 runs"; for i in 1 2 3; do timeout 14 cpp/loco --network_interface=lo --set_fsm_id=500 > log/c.out 2>&1; echo -n "$? "; done; echo
