import faulthandler, sys, time
from realtime.g1_adapter import mock_robot as R
o=R.SimBody.step
def step(self):
    faulthandler.dump_traceback_later(0.4, repeat=False, file=sys.stderr); o(self)
R.SimBody.step=step
R.main()
