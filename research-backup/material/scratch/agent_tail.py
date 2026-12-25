import json, sys
path, n, width = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rows = [json.loads(l) for l in open(path)]
out = []
for r in rows:
    m = r.get("message") or {}
    c = m.get("content")
    if isinstance(c, str):
        out.append((r.get("type"), "text", c))
    elif isinstance(c, list):
        for b in c:
            if b.get("type") == "text": out.append((r.get("type"), "text", b["text"]))
            elif b.get("type") == "tool_use": out.append((r.get("type"), "call", json.dumps(b.get("input"), ensure_ascii=False)))
            elif b.get("type") == "tool_result":
                t = b.get("content"); t = t if isinstance(t, str) else " ".join(x.get("text", "") for x in t or [] if isinstance(x, dict))
                out.append((r.get("type"), "result", t))
for a, k, t in out[-n:]:
    print(f"--- {a} {k}\n{t[:width]}")
