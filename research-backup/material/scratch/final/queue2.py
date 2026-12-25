"""Runs the chunks of an evaluation round, N at a time, each in a frozen copy of the code. A finished chunk is not repeated.
   queue.py ROUND FIRST JOBS [WORKTREE]"""
import os, subprocess, sys, time
from pathlib import Path
name, first, jobs = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); W = sys.argv[4] if len(sys.argv) > 4 else "/home/user/wt/eval"
O = Path("/tmp/claude-0/s/952302915169/scratchpad/final", name); O.mkdir(parents=True, exist_ok=True); (O / "tmp").mkdir(exist_ok=True)
B = "realtime.benchmarks."
C = [("near", [[B + "near_field", "--scene", "all", "--runs", "10", "--first", str(first), "--jobs", "1"]])]
C += [("reloc", [[B + "relocalisation", "make", str(O / "reloc"), "--seed", str(first // 100), "--jobs", "1"], [B + "relocalisation", "score", str(O / "reloc"), "--jobs", "1"]])]
for scene, n in (("office", 4), ("crossing", 4), ("ledge", 2), ("corridor", 1)):
    C += [(f"loop_{scene}_{k}", [[B + "closed_loop_batch", scene, "--runs", "10", "--first", str(first + 10 * k), "--jobs", "1", "--out", str(O / "loop")]]) for k in range(n)]
C += [(f"find_{k}", [[B + "find_object", "--runs", "1", "--first", str(first + k), "--jobs", "1", "--tmp", str(O / "tmp"), "--log", str(O / "find.jsonl"), "--out", str(O / "find")]]) for k in range(12)]
C += [(f"fault_{s}_{k}", [[B + "fault_matrix", "--scene", s, "--first", str(first + k), "--runs", "1", "--jobs", "1", "--log", str(O / f"fault_{s}_{k}.jsonl")]]) for k in range(2) for s in ("office", "crossing")]
for scene, n in (("office", 2), ("crossing", 2), ("ledge", 1), ("corridor", 1)):
    C += [(f"depth_{scene}_{k}", [[B + "closed_loop_batch", scene, "--runs", "10", "--first", str(first + 10 * k), "--jobs", "1", "--depth", "--out", str(O / "depth")]]) for k in range(n)]
C += [(f"alike_{k}", [[B + "find_object", "--runs", "3", "--first", str(first + 3 * k), "--jobs", "1", "--task", "new", "--lookalike", "--tmp", str(O / "tmp"), "--log", str(O / "alike.jsonl")]]) for k in range(4)]
C += [(f"model_{s}_{k}", [[B + "model_delay", s, "--tuned", "--runs", "4", "--first", str(first + 4 * k), "--jobs", "1", "--log", str(O / f"model_{s}_{k}.jsonl")]]) for k in range(5) for s in ("crossing", "office")]
try: open("/proc/self/autogroup", "w").write("5")
except OSError: pass
env = {**os.environ, "OMP_NUM_THREADS": "1", "PYTHONPATH": W, "PYTHONSAFEPATH": "1"}; only = os.environ.get("ONLY", "").split(); todo = [c for c in C if not (O / (c[0] + ".done")).exists() and (not only or c[0] in only)]; running = {}
print(time.strftime("%H:%M"), len(C), "chunks,", len(todo), "to do", flush=True)
while todo or running:
    while todo and len(running) < jobs and not (O / "pause2").exists():
        n, cmds = todo.pop(0)
        script = " && ".join(" ".join(["/home/user/venvs/rt/bin/python", "-m", *c]) + (" || true" if "closed_loop_batch" in c[0] else "") for c in cmds)
        running[n] = (subprocess.Popen(["bash", "-c", script], cwd="/home/user/work", env=env, stdout=open(O / (n + ".txt"), "w"), stderr=subprocess.STDOUT), time.time())
    time.sleep(1)
    for n, (p, t0) in list(running.items()):
        if p.poll() is not None:
            del running[n]
            if p.returncode == 0: (O / (n + ".done")).touch()
            print(time.strftime("%H:%M"), n, "exit", p.returncode, round(time.time() - t0), "s,", len(todo), "left", flush=True)
print("all done", flush=True)
