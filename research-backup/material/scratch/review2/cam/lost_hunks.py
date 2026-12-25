"""Lines that a branch added and that the merged version does not contain (whitespace ignored), and lines a branch removed that are still there.
Read only."""
import subprocess, sys
R = "/home/user/wt/r_cam"
def git(*a):
    return subprocess.run(["git", "-C", R, *a], capture_output=True, text=True).stdout
base, head = "3536d81", "f74d335"
for b in ("wt/faults", "wt/find", "wt/monitor"):
    for f in git("diff", "--name-only", f"{base}..{b}", "--", "realtime").split():
        here = git("show", f"{head}:{f}")
        have = {l.strip() for l in here.splitlines()}
        mid = {l.strip() for l in git("show", f"99f93ec:{f}").splitlines()}
        old = {l.strip() for l in git("show", f"{base}:{f}").splitlines()}
        new = [l for l in git("show", f"{b}:{f}").splitlines()]
        added = [l for l in new if l.strip() and l.strip() not in old]
        lost = [l for l in added if l.strip() not in have]
        news = {l.strip() for l in new}
        removed = [l for l in git("show", f"{base}:{f}").splitlines() if l.strip() and l.strip() not in news]
        back = [l for l in removed if l.strip() in have and len(l.strip()) > 12]
        if lost or back:
            print(f"== {b} {f}: {len(lost)} of {len(added)} added lines differ, {len(back)} removed lines are still there")
            for l in lost: print("   +", l.strip()[:230])
            for l in back: print("   -", l.strip()[:230])
