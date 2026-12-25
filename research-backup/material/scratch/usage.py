"""usage.py OUT NAME=PATTERN...: CPU (cores) and memory of the processes whose command line contains PATTERN, until OUT.stop exists"""
import json, os, sys, time
out, want = sys.argv[1], [a.split("=", 1) for a in sys.argv[2:]]
tick = os.sysconf("SC_CLK_TCK"); page = os.sysconf("SC_PAGE_SIZE")
last, rec = {}, {n: {"cpu": [], "rss": [], "pss": []} for n, _ in want}
def procs():
    for p in os.listdir("/proc"):
        if p.isdigit():
            try: yield int(p), open(f"/proc/{p}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="ignore")
            except OSError: pass
while not os.path.exists(out + ".stop"):
    now = time.monotonic()
    for pid, cmd in procs():
        for n, pat in want:
            if pat in cmd and "usage.py" not in cmd and "/bin/bash" not in cmd and "timeout" not in cmd.split(" ")[0]:
                try:
                    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split(); c = (int(f[11]) + int(f[12])) / tick
                    smaps = open(f"/proc/{pid}/smaps_rollup").read()
                    kb = {l.split(":")[0]: int(l.split()[1]) for l in smaps.splitlines()[1:]}
                except (OSError, IndexError): continue
                if pid in last: rec[n]["cpu"].append((c - last[pid][0]) / (now - last[pid][1]))
                last[pid] = (c, now); rec[n]["rss"].append(kb["Rss"] / 1024); rec[n]["pss"].append(kb["Pss"] / 1024)
    time.sleep(1.0)
def q(v, p): v = sorted(v); return round(v[min(len(v) - 1, int(p * len(v)))], 2) if v else None
json.dump({n: {"cpu_mean": round(sum(r["cpu"]) / max(1, len(r["cpu"])), 2), "cpu_p95": q(r["cpu"], .95), "rss_max_mb": q(r["rss"], 1), "pss_max_mb": q(r["pss"], 1), "n": len(r["cpu"])} for n, r in rec.items()}, open(out, "w"), indent=1)
