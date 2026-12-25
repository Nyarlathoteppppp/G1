cd /home/user/G1; export OMP_NUM_THREADS=1
R="import sys; sys.path.insert(0,'/home/user/G1'); import pytest; sys.exit(pytest.main(['-q','-p','no:cacheprovider']+sys.argv[1:]))"
/home/user/venvs/rt/bin/python -I -c "$R" realtime/tests/test_calibration.py realtime/tests/test_visualization.py 2>&1 | tail -4
/home/user/venvs/lingbot_local/bin/python -I -c "$R" realtime/tests/test_lingbot_local.py 2>&1 | tail -4
/home/user/venvs/semantic_memory/bin/python -I -c "$R" realtime/tests/test_semantic_memory.py 2>&1 | tail -4
/home/user/venvs/rt/bin/python -I -c "$R" realtime/tests/test_lingbot_local.py realtime/tests/test_semantic_memory.py 2>&1 | tail -4
