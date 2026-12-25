#!/bin/bash
# run_arm.sh LOG pytest-args...
D=/home/user/build/arm; P=$D/python/cpython-3.12.13-linux-aarch64-gnu; log=$1; shift
echo -8 > /proc/self/autogroup
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONSAFEPATH=1
cd $D/tree; export QEMU_LD_PREFIX=/usr/aarch64-linux-gnu QEMU_SET_ENV=LD_LIBRARY_PATH=$D
time qemu-aarch64 -cpu cortex-a76 $P/bin/python3.12 -c "import sys; sys.path[:0]=['$D/tree','$D/site']; import pytest; sys.exit(pytest.main(['-q','-p','no:cacheprovider',*sys.argv[1:]]))" "$@" > $log 2>&1
echo "exit $?" >> $log
