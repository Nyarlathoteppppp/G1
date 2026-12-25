cd "$1"; python3 -I scripts/lo_mc_up.py; P=venv312b/bin/python
two() { (timeout 14 $2 > log/v.out 2>&1; echo $? > log/v.rc) & sleep 0.5; timeout 14 $3 > log/p.out 2>&1; prc=$?; wait; printf '%-52s first exit=%s second exit=%s | %s | %s\n' "$1" "$(cat log/v.rc)" "$prc" "$(tail -1 log/v.out | cut -c1-150)" "$(tail -1 log/p.out | cut -c1-150)"; }
for i in 1 2 3; do two "C++0.10.2 pub | py3.12/0.10.5 sub (#$i)" "cpp/pub lo 1 6" "$P scripts/dds_sub.py lo 1 4"; done
for i in 1 2 3; do two "C++0.10.2 sub | py3.12/0.10.5 pub (#$i)" "cpp/sub lo 1 7" "$P scripts/dds_pub.py lo 1 100 3"; done
two "py3.12/0.10.5 500 Hz self loop" "$P scripts/dds_sub.py lo 1 9" "$P scripts/dds_pub.py lo 1 500 5"
(timeout 20 $P scripts/mock_sport.py 0 lo 9 > log/mock.out 2>&1) & sleep 1.2; for a in "--set_fsm_id=500" "--set_velocity=0.3 0 0.1 0.5"; do timeout 8 cpp/loco --network_interface=lo "$a" > /dev/null 2>&1; echo "C++ loco exit=$?"; done; wait; grep mock log/mock.out
