"""REPRODUCTION. fault "command_loss: commands do not reach the robot" lets zero commands through (closed_loop.py:365). In the cases
`adapter_restart` the simulated robot is therefore stopped by the safety gate through an adapter that is dead, not by its own watchdog.
Shown by taking the watchdog away: the matrix still says "as expected". Simulation.

usage: repro_dead_adapter_brakes.py [scene]"""
import sys
from dataclasses import replace
import numpy as np
from realtime.benchmarks import fault_matrix as fm
from realtime.simulation import closed_loop as cl

scene = sys.argv[1] if len(sys.argv) > 1 else "crossing"
start = fm.poses(scene, 1)[0]
case = next(c for c in fm.CASES if c.name == "adapter_restart:1.5")
config, guard = cl.RunConfig, cl.ClosedLoop._guard


def nothing_passes(self):
    """_guard as it is, but during `command_loss` nothing at all reaches the robot, like the name says."""
    at = self.at
    if self.fault("command_loss"):
        self.at = lambda t, fn, *a: None if fn == self._execute else at(t, fn, *a)
    try:
        guard(self)
    finally:
        self.__dict__.pop("at", None)


for text, watchdog, silent in (("as merged                                     ", 0.4, False), ("robot WITHOUT its watchdog (60 s instead of 0.4)", 60.0, False),
                               ("nothing passes a dead adapter                 ", 0.4, True), ("nothing passes, robot without its watchdog     ", 60.0, True)):
    cl.RunConfig = lambda *a, **k: replace(config(*a, **k), command_duration=watchdog, max_time=fm.BEGIN + case.duration + 12.0)
    cl.ClosedLoop._guard = nothing_passes if silent else guard
    r = fm.one((scene, case, 0, start, None))
    bad = [v for v in fm.violations(r, case) if "instead of arrived" not in v]        # the run is cut short here
    print(f"{text} stopped after {r['stopped_after']} s, walked {r['walked_m']} m, contacts {len(r['contacts'])} | matrix: {bad or 'as expected'}", flush=True)
