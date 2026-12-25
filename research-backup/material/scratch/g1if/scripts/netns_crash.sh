cd "$1"; python3 -I scripts/lo_mc_up.py
two() { # title ; victim(0.10.2) cmd ; peer cmd
  (timeout 14 $2 > log/v.out 2>&1; echo $? > log/v.rc) & sleep 0.5; timeout 14 $3 > log/p.out 2>&1; prc=$?; wait
  printf '%-66s 0.10.2 process exit=%s  peer exit=%s\n' "$1" "$(cat log/v.rc)" "$prc"; }
for i in 1 2 3; do two "same topic: C++ pub LowState_ | py11 sub LowState_ (#$i)" "cpp/pub lo 1 4" "venv312/bin/python scripts/dds_sub.py lo 1 3"; done
for i in 1 2; do two "same topic: C++ sub LowState_ | py11 pub LowState_ (#$i)" "cpp/sub lo 1 6" "venv312/bin/python scripts/dds_pub.py lo 1 100 3"; done
for i in 1 2; do two "same topic: py0.10.2 sub LowState_ | py11 pub LowState_ (#$i)" "venv310/bin/python scripts/dds_sub.py lo 1 6" "venv312/bin/python scripts/dds_pub.py lo 1 100 3"; done
two "other topic: C++ pub LowState_ | py11 pub String_ on rt/foo" "cpp/pub lo 1 6" "venv312/bin/python scripts/str_node.py pub rt/foo 4"
two "other topic: C++ pub LowState_ | py11 sub String_ on rt/foo" "cpp/pub lo 1 6" "venv312/bin/python scripts/str_node.py sub rt/foo 4"
two "simple type: py0.10.2 sub String_ | py11 pub String_ same topic" "venv310/bin/python scripts/str_node.py sub rt/foo 6" "venv312/bin/python scripts/str_node.py pub rt/foo 4"; tail -1 log/v.out
two "simple type: py0.10.2 pub String_ | py11 sub String_ same topic" "venv310/bin/python scripts/str_node.py pub rt/foo 6" "venv312/bin/python scripts/str_node.py sub rt/foo 4"; tail -1 log/p.out
two "control: C++ pub LowState_ | py0.10.2 sub LowState_" "cpp/pub lo 1 4" "venv310/bin/python scripts/dds_sub.py lo 1 3"
two "control: C++ pub LowState_ | py0.10.5 sub LowState_" "cpp/pub lo 1 4" "venv310_0105/bin/python scripts/dds_sub.py lo 1 3"
