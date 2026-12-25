"""Q: a guidance slot left behind by the version before this change (no `frame`, no `phrase`)."""
import sys, os, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from realtime.runtime import contract
from realtime.runtime.messages import pack
PRE = f"rvmf{os.getpid()}q_"
slot = contract.slot(contract.GUIDANCE, True, prefix=PRE)
# the header that Guidance.buffer of 2cc65d7 wrote
slot.write(pack({"t": 1.0, "goal": None, "exhausted": False, "session": 5.0, "localised": True, "map_t": 1.0, "goal_sigma": 0.0}, {"T": np.eye(4)}))
for k in range(2):
    p = subprocess.run([sys.executable, "-m", "realtime.runtime.app", "mapping", "--prefix", PRE], capture_output=True, text=True, timeout=30)
    print("start", k + 1, "-> exit code", p.returncode, p.stderr.strip().splitlines()[-1:], "; slot still there:", os.path.exists("/dev/shm/" + PRE + "guidance"))
slot.close()
