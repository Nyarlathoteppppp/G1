"""walked.py old|new <bag> args... : the benchmark with the previous or the current compiled core"""
import sys, importlib.util; sys.path.insert(0, '/home/user/G1')
which = sys.argv.pop(1)
import realtime
if which == 'old':
    spec = importlib.util.spec_from_file_location('realtime._core', '/tmp/claude-0/s/952302915169/scratchpad/_core_before_localmap.so'); m = importlib.util.module_from_spec(spec); sys.modules['realtime._core'] = m; spec.loader.exec_module(m); realtime._core = m
from realtime import _core; print(which, _core.__file__)
from realtime.benchmarks.walked_ground import main; main()
