cd "$1"; python3 -I scripts/lo_mc_up.py
filt() { grep -vE "invalid type object|Deprec"; }
run() { echo "### $1"; (eval "timeout 14 $2" > log/a.out 2>&1; echo "   sub exit=$? : $(filt < log/a.out | tail -1 | cut -c1-170)") & sleep 0.3
  eval "timeout 14 $3" > log/b.out 2>&1; echo "   pub exit=$? : $(filt < log/b.out | tail -1 | cut -c1-170)"; wait; }
for i in 1 2 3; do run "repeat $i: C++0.10.2 pub, py11.1.1 sub"  "venv312/bin/python scripts/dds_sub.py lo 1 5" "cpp/pub lo 1 3"; done
run "C++0.10.2 -> py0.10.5" "venv310_0105/bin/python scripts/dds_sub.py lo 1 7" "cpp/pub lo 1 4"
run "py0.10.5 -> C++0.10.2" "cpp/sub lo 1 8" "venv310_0105/bin/python scripts/dds_pub.py lo 1 100 3"
run "C++0.10.2 -> py11.1.1 without type info" "venv312/bin/python scripts/notype.py scripts/dds_sub.py lo 1 7" "cpp/pub lo 1 4"
run "py11.1.1 without type info -> C++0.10.2" "cpp/sub lo 1 8" "venv312/bin/python scripts/notype.py scripts/dds_pub.py lo 1 100 3"
