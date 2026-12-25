"""A fault that cannot do anything in a run is said to be refused (commit 5d628d9), and the matrix is said to contain every kind of
fault (commit ec3d31f). Which kinds are neither refused nor in the matrix? Simulation, no run needed."""
import dataclasses, inspect
from realtime.benchmarks.fault_matrix import CASES
from realtime.simulation import closed_loop as cl
from realtime.simulation.world import SCENES

in_matrix = {k for c in CASES for k in (c.parts or (c.kind,))}
print("kinds of faults that no case of the matrix contains:", sorted(set(cl.FAULTS) - in_matrix))
print("defaults of a run: camera", repr(cl.RunConfig().camera), "depth", repr(cl.RunConfig().depth))
for kind in cl.FAULTS:
    try:
        sim = cl.ClosedLoop(SCENES["office"](), cl.RunConfig(faults=(cl.Fault(kind, 1.0, 1.0),)))
        print(f"  {kind:16s} accepted" + ("   <- this run has no depth camera, the fault cannot do anything" if kind == "depth_loss" and sim.depth is None else ""))
    except ValueError as e:
        print(f"  {kind:16s} refused: {e}")
