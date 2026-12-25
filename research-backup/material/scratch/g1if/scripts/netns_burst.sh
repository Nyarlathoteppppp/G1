cd "$1"; python3 -I scripts/lo_mc_up.py
for P in venv310/bin/python venv312b/bin/python; do echo "== $P"; ( timeout 40 $P scripts/burst.py srv 18 2>&1 | grep -vE "Deprec|\[Server" ) & sleep .8; timeout 30 $P scripts/burst.py cli 2>&1 | grep -vE "Deprec|\[Client"; wait; done
