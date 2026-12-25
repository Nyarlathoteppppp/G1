"""bk_pick.py: which files go into the archive of research material. Writes bk_pick.json; prints what is taken and what is left out, by directory."""
import json, os, re, sys
from collections import defaultdict
from pathlib import Path
O = "/tmp/claude-0/s/952302915169/scratchpad/"; W = "/home/user/work/"
rows = json.load(open(O + "bk_scan.json"))
THIRD = re.compile("|".join([          # downloaded from other people: papers, web pages, source code, model files
    r"^S/pub_review/links/(dl|site|mermaid)/", r"^S/pub_review/numbers_en/https", r"^S/novelty-search/(html|cache|pdf_)", r"^S/design/literature/pdf",
    r"^S/deployment-latency/(jetson|arxiv|web|web2|pdf|pdf2|ros|tf|unitree|hf)/", r"^S/fusion-survey/(papers|web|data)/", r"^S/lingbot-ecosystem/(nav|web|arxiv|recon|hf\d*|ms)/",
    r"^S/lingbot-navi-source/(paper|hf)/", r"^S/g1if/(cdds010|web)/", r"^S/audit-lidar/ref/", r"^S/rs/", r"^W/novelty/(p|abs)/", r"^W/refute/dl/", r"^W/detectors/", r"node_modules/", r"site-packages/"]))
COPY = re.compile(r"/(wt|wt_c0|wt_ghost1|wt_turn2|old|wt_old|r_[a-z]+)/realtime/|^S/(wt|copy|clone)[^/]*/realtime/|CMakeFiles|/CMakeCache.txt|cmake_install.cmake|\.ninja|/build[^/]*/|/tmp[a-z0-9_]{8}/|^S/bk_")
SECRET = re.compile(r"\.env|\.netrc|credentials|token", re.I)
take, left = [], defaultdict(lambda: [0, 0])
for r in rows:
    p = r["path"]; q = "S/" + p[len(O):] if p.startswith(O) else "W/" + p[len(W):] if p.startswith(W) else "R" + p
    why = "in git" if r["in_git"] else "duplicate" if r["dup_of"] else "third party" if THIRD.search(q) else "copy or build" if COPY.search(q) else "name looks secret" if SECRET.search(Path(p).name) else ""
    if not why and r["size"] > 6e6: why = "larger than 6 MB"
    if why: left[why][0] += 1; left[why][1] += r["size"]
    else: take.append((q, p, r["size"], r["sha"]))
json.dump(take, open(O + "bk_pick.json", "w"))
print("taken", len(take), round(sum(t[2] for t in take) / 1e6, 1), "MB")
for k, (n, s) in left.items(): print("left out:", k, n, round(s / 1e6, 1), "MB")
d = defaultdict(lambda: [0, 0, set()])
for q, p, s, _ in take:
    k = "/".join(q.split("/")[:3 if q.count("/") > 2 else 2]) if q.count("/") > 1 else q.split("/")[0]; d[k][0] += 1; d[k][1] += s; d[k][2].add(Path(q).suffix)
for k, (n, s, e) in sorted(d.items(), key=lambda x: -x[1][1])[:int(sys.argv[1]) if len(sys.argv) > 1 else 70]: print(f"{s/1e6:7.2f} MB {n:5d}  {k}  {' '.join(sorted(e))[:70]}")
