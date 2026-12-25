"""A core whose mapping thread stopped 60 s ago; argument: page to serve."""
import sys,time,numpy as np
from pathlib import Path
from realtime.runtime.core import RealtimeCore
from realtime.visualization import live
from realtime.visualization.protocol import Type
live.PAGE=Path(sys.argv[1]); v=live.LiveView(RealtimeCore(),port=int(sys.argv[2]),source="停住的核心")
with v._lock: v._inbox[Type.POSE]=(0.,np.eye(4),np.zeros(3),.02,time.monotonic()-60)
v.update(0.); time.sleep(75)
