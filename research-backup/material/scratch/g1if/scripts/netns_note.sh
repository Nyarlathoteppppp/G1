cd "$1"; python3 -I scripts/lo_mc_up.py; P=venv312b/bin/python; G=/home/user/ref/unitreerobotics/unitree_rl_gym
( timeout 30 $P from_note/sim_robot.py 1 lo 12 $G 2>&1 | grep -vE "Deprec|^\[Server" ) & sleep .8; timeout 25 $P scripts/sim_client.py 1 lo 0.4 2>&1 | grep -vE "Deprec|^\[Client"; wait
