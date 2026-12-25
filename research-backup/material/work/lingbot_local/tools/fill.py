import sys, pathlib
p=pathlib.Path("/home/user/G1/docs/realtime/notes/lingbot-local-bridge.md"); s=p.read_text()
for f in sys.argv[1:]:
    tag=f"@@{pathlib.Path(f).stem.upper()}@@"; assert tag in s, tag
    s=s.replace(tag,pathlib.Path(f).read_text().rstrip("\n"))
p.write_text(s)
