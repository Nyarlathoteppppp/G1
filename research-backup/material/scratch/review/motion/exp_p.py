"""P: the channel prefix that `python -m realtime.simulation.live_robot office` uses. No simulation is started: the class is replaced by a stub."""
import sys
from realtime.simulation import live_robot
from realtime.runtime import contract
class Stub:
    def __init__(self, *a, **k): print("LiveRobot", a, k, "| prefix of the real robot:", contract.PREFIX); raise SystemExit
live_robot.LiveRobot = Stub
live_robot.main(["office"])
