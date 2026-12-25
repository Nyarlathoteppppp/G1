"""Breaks one rule of the depth camera at a time in a copy and lists the tests that notice."""
import os, re, shutil, subprocess, sys
from pathlib import Path
O = Path("/tmp/claude-0/s/952302915169/scratchpad/mut"); T = O / "realtime"; B = O / "build"; PY = "/home/user/venvs/rt/bin/python"
open("/proc/self/autogroup", "w").write("8")
if not T.exists():
    shutil.copytree("/home/user/G1/realtime", T, symlinks=True)
env = {**os.environ, "OMP_NUM_THREADS": "1"}
def build():
    subprocess.run(["cmake", "-S", T / "cpp", "-B", B, "-G", "Ninja", f"-DPython_EXECUTABLE={PY}"], check=True, capture_output=True)
    r = subprocess.run(["cmake", "--build", B, "--parallel", "2"], capture_output=True, text=True)
    if r.returncode: raise SystemExit(r.stdout[-3000:])
def tests():
    code = f"import sys; sys.path.insert(0,'{O}'); import pytest; sys.exit(pytest.main(['-q','-p','no:cacheprovider','--no-header','{T}/tests/test_near_field.py']))"
    r = subprocess.run([PY, "-I", "-c", code], capture_output=True, text=True, env=env, cwd=O)
    return re.findall(r"^(?:FAILED|ERROR) \S+::(\w+)", r.stdout, re.M), r.stdout.strip().splitlines()[-1]
M = "cpp/src/local_map.cpp"; N = "mapping/near_field.py"; F = "runtime/front.py"
MUT = [
 ("a LiDAR return does not remove what the camera wrote", M, "near_[q] & (crossed | hit_[q])", "near_[q] & crossed"),
 ("a LiDAR ray does not remove what the camera wrote", M, "near_[q] & (crossed | hit_[q])", "near_[q] & hit_[q]"),
 ("the camera writes where the LiDAR has just looked through", M, "if ((through_[0][q] | through_[1][q] | through_[2][q]) & bit) continue;", ""),
 ("only the last scan counts for that", M, "if ((through_[0][q] | through_[1][q] | through_[2][q]) & bit) continue;", "if (through_[scan_ % 3][q] & bit) continue;"),
 ("the camera overrules what the LiDAR knows", M, "if (known_[q] & bit) continue;", ""),
 ("one picture is enough", M, "odds_[k] = std::min(cfg_.near_hi, odds_[k] + cfg_.near_step);", "odds_[k] = cfg_.near_hi;"),
 ("rays of the camera remove nothing", M, "odds -= cfg_.near_step;", ""),
 ("rays of the camera may remove anything", M, "for (uint64_t r = near_ray_[q] & near_[q]; r; r &= r - 1) {", "for (uint64_t r = near_ray_[q]; r; r &= r - 1) {"),
 ("walking people leave a wall", M, "if (!walks) hits[i]", "hits[i]"),
 ("own body is not taken out", N, "return points[~((b > lo) & (b < hi)).all(1)]", "return points"),
 ("old pictures are used", N, "or t - k[0] > c.max_age", ""),
 ("a camera far off is used", N, 'self.state = "misaligned" if off else "aligned"', 'self.state = "aligned"'),
 ("the turn is not corrected", N, "self.turn += gain", "self.turn += 0 * gain"),
 ("the height is not corrected", N, "self.shift -= gain", "self.shift -= 0 * gain"),
 ("the lens is not moved with the correction", N, "(self.lens + self.shift)", "self.lens"),
 ("used before it is aligned", N, '"aligned" if self.compared >= c.settle else "waiting"', '"aligned"'),
]
build(); f, last = tests(); print("untouched:", f, last, flush=True)
for name, file, old, new in MUT:
    p = T / file; s = p.read_text(); assert s.count(old) == 1, (name, s.count(old))
    p.write_text(s.replace(old, new))
    try:
        if file == M: build()
        f, last = tests()
    finally:
        p.write_text(s)
    print(("caught  " if f else "MISSED  ") + name, "|", ", ".join(f), "|", last, flush=True)
build(); print("done", flush=True)
