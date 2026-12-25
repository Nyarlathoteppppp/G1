"""bk_agent.py FILE FROM TO WIDTH: the commands' descriptions and the results of an agent, in order"""
import json, sys
f, a, b, w = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
out = []
for l in open(f):
    m = json.loads(l).get("message") or {}
    c = m.get("content")
    if isinstance(c, str):
        out.append((m.get("role"), "text", c)); continue
    for x in c or []:
        if x.get("type") == "text": out.append((m["role"], "TEXT", x["text"]))
        elif x.get("type") == "tool_use": out.append((m["role"], "call", (x["input"].get("description") or "") + " :: " + str(x["input"].get("command") or x["input"])[:160].replace("\n", " ")))
        elif x.get("type") == "tool_result":
            t = x["content"] if isinstance(x["content"], str) else " ".join(y.get("text", "") for y in x["content"])
            out.append((m["role"], "result", t))
print(len(out), "entries")
for k, (r, kind, t) in list(enumerate(out))[a:b]:
    if kind == "result" and len(t) > w: t = t[: w // 3] + "\n   [...]\n" + t[-2 * w // 3:]
    print(f"--{k} {kind}: {t[:w * 3]}")
