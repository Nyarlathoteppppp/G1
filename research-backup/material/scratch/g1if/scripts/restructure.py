p = "/home/user/G1/docs/realtime/notes/g1-interfaces.md"
s = open(p, encoding="utf-8").read()
i = s.index("### 3.4 视场重合"); block = s[i:].rstrip() + "\n\n"; s = s[:i].rstrip() + "\n"
j = s.index("## 8. 没有真机时"); s = s[:j] + block + s[j:]
assert s.count("共 25 个 URDF") == 1 and s.count("（25 个文件里除") == 1
s = s.replace("共 25 个 URDF", "共 23 个 `.urdf`").replace("（25 个文件里除", "（23 个文件里除")
open(p, "w", encoding="utf-8").write(s)
