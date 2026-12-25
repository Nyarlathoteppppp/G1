cd "$1"; python3 -I scripts/lo_mc_up.py
for pair in "venv310 venv312" "venv312 venv310"; do set -- $pair; echo "### [multicast lo] pub=$1 sub=$2"
  (timeout 20 $2/bin/python scripts/dds_sub.py lo 1 8 2>&1 | grep -v Deprec | tail -3) & (timeout 20 $1/bin/python scripts/dds_pub.py lo 1 500 4 2>&1 | tail -3); wait; done
