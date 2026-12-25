"""Findings of the page review, numbered.   list.py [AGENT [FROM TO]]"""
import json, sys
J="/root/.claude/projects/-home-user-G1/261c2a95-a4fa-54f8-a44b-cd31593c2854/subagents/workflows/wf_228bfd99-205/journal.jsonl"
names, out = {}, {}
for l in open(J):
    r = json.loads(l)
    if r.get("type") == "started": names[r.get("agentId")] = r.get("label")
    if r.get("type") == "result": out[names.get(r.get("agentId"), r.get("agentId"))] = r.get("result") or r.get("value")
if len(sys.argv) == 1:
    for k, x in out.items(): print(k, len(x["findings"]), {s: sum(f["severity"] == s for f in x["findings"]) for s in sorted({f["severity"] for f in x["findings"]})})
else:
    x = out[sys.argv[1]]; a, b = (int(v) for v in sys.argv[2:4]) if len(sys.argv) > 3 else (0, 99)
    for i, f in enumerate(x["findings"][a:b], a):
        print(f"### {sys.argv[1]} {i} [{f['severity']}] {f['where']}\nQUOTE: {f['quote']}\nPROBLEM: {f['problem']}\nEVIDENCE: {f['evidence']}\nFIX: {f['fix']}\n")
