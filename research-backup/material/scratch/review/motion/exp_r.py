"""R: what a restarted mapping process takes over, after kill -9 and after an end by an exception (or SIGTERM), full stack."""
import os, shutil, signal, subprocess, sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
where = "/tmp/claude-0/s/952302915169/scratchpad/review/motion/autosave_r"
shutil.rmtree(where, ignore_errors=True)
s = Stack("review_motion_r_", "--autosave", where, "--autosave-period", "4")
def show(text):
    g = s.guidance(); st = s.until("mapping", {"do": "status"})
    print(f"{text:46s} goal {None if g.goal is None else g.goal.position[:2].tolist()}, map frame {g.frame}, keyframes {st['keyframes']}, voxels {st['voxels']}, localised {st['localised']}, safety {st['safety']} {st['mode']}", flush=True)
try:
    s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}); s.until("control", {"do": "arm"}); time.sleep(9.0)
    show("before")
    for name, how in (("kill -9", lambda: os.kill(s.children()["mapping"], signal.SIGKILL)),
                      ("exception (goto nan, stands for any other)", lambda: s.ask("mapping", {"do": "goto", "x": float("nan"), "y": 0.0}))):
        how(); time.sleep(12.0); show("12 s after " + name)
finally: s.close(); shutil.rmtree(where, ignore_errors=True)
for t, l in s.out:
    if "mapping" in l and "[" in l: print("   ", l)
