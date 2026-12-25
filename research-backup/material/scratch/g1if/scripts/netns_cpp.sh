cd "$1"; python3 -I scripts/lo_mc_up.py          # private netns: multicast-capable lo, like a real NIC
filt() { grep -vE "invalid type object|Deprec"; }
t() { echo "### $1"; shift; }
run() { # title ; sub cmd ; pub cmd
  echo "### $1"; (eval "timeout 14 $2" > log/a.out 2>&1; echo "   sub exit=$? : $(filt < log/a.out | tail -1 | cut -c1-200)") & sleep 0.3
  eval "timeout 14 $3" > log/b.out 2>&1; echo "   pub exit=$? : $(filt < log/b.out | tail -1 | cut -c1-200)"; wait; }
run "C++0.10.2 -> C++0.10.2"        "cpp/sub lo 1 6"                                    "cpp/pub lo 1 3"
run "py0.10.2 -> C++0.10.2"         "cpp/sub lo 1 8"                                    "venv310/bin/python scripts/dds_pub.py lo 1 100 3"
run "C++0.10.2 -> py0.10.2"         "venv310/bin/python scripts/dds_sub.py lo 1 7"      "cpp/pub lo 1 4"
run "py11.1.1 -> C++0.10.2"         "cpp/sub lo 1 8"                                    "venv312/bin/python scripts/dds_pub.py lo 1 100 3"
run "C++0.10.2 -> py11.1.1"         "venv312/bin/python scripts/dds_sub.py lo 1 7"      "cpp/pub lo 1 4"
