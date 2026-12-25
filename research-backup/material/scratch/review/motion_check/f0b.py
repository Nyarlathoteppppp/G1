import os, sys
os.environ["G1_RL_GYM"] = "/nonexistent"
from realtime.runtime import contract
P = f"mchkn{os.getpid()}_"
from realtime.simulation.live_robot import LiveRobot
try: LiveRobot("office", prefix=P); print("started")
except BaseException as e: print("without the assets:", type(e).__name__, str(e)[:140])
print("channels created:", [f for f in os.listdir("/dev/shm") if f.startswith(P)])
for f in os.listdir("/dev/shm"):
    if f.startswith(P): os.unlink("/dev/shm/" + f)
