"""Which tests notice that a kind of fault has no effect? Every kind is switched off in turn."""
import sys, pytest
from realtime.simulation import closed_loop
old = closed_loop.ClosedLoop.fault
class Names:
    def __init__(self): self.bad = []
    def pytest_runtest_logreport(self, report):
        if report.failed: self.bad.append(report.nodeid.split("::")[-1])
for kind in sys.argv[1:]:
    closed_loop.ClosedLoop.fault = lambda self, *kinds, off=kind: old(self, *[k for k in kinds if k != off])
    n = Names()
    pytest.main(["-q", "-p", "no:cacheprovider", "--tb=no", "--no-header", "-q", "/home/user/wt/faults/realtime/tests/test_faults.py"], plugins=[n])
    print("WITHOUT", kind, "->", n.bad, flush=True)
