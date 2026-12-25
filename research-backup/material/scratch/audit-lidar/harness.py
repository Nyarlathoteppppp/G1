"""Run ORIGINAL capture/estimate/surfel code pieces separately and time them. Args via functions."""
import sys, os, time, resource, pathlib
for k in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS"): os.environ[k]="1"
SRC=pathlib.Path(__file__).parent/'src'
sys.path.insert(0,str(SRC/'lidar')); sys.path.insert(0,str(SRC))
import numpy as np
from capture import Flight
import estimate
from estimate import native, solve, combine, aggregate
_mod=None
def surfel(out='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out'):
    global _mod
    if _mod is None: _mod=native(pathlib.Path(out))
    return _mod
def rss_mb():
    with open('/proc/self/statm') as f: return int(f.read().split()[1])*4096/1e6
