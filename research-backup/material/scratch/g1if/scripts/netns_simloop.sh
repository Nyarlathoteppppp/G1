cd "$1"; python3 -I scripts/lo_mc_up.py; P=venv312b/bin/python
for a in "0.4" "1.0" "0.4 cont"; do ( timeout 30 $P scripts/sim_robot.py 1 lo 12 2>&1 | grep -vE "Deprec|^\[Server|^\[Client" ) & sleep .8; timeout 25 $P scripts/sim_client.py 1 lo $a 2>&1 | grep -vE "Deprec|^\[Client"; wait; echo; done
