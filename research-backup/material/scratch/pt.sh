#!/bin/bash
# pt.sh <test files or args>: pytest in the rt environment
echo -8 > /proc/self/autogroup 2>/dev/null; export OMP_NUM_THREADS=1; cd /home/user/G1
args=$(printf "'%s'," "$@"); /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); import pytest; sys.exit(pytest.main(['-q','-p','no:cacheprovider',$args]))"
