"""Candidates for new findings: malformed requests, a second instance, failing autosave."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
import json, socket, io, contextlib
from realtime.runtime.links import Inbox, Link
print("--- malformed datagrams for an inbox")
def raw(name, data):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM); s.connect(f"/dev/shm/{P}{name}.sock"); s.send(data); s.close()
box = Inbox("probe", P)
for data in (b"", b"[]", b"5", b"null", b'"x"', b"{", b"\xff\xfe", b'{"do": ["goto"]}', b'{"do": null}', b"[" * 5000):
    try:
        raw("probe", data); got = list(box.poll()); print("  ", data[:20], "->", got)
        for q in got:
            box.reply(q, {"ok": False})
    except Exception as e: print("  ", data[:20], "-> raised", type(e).__name__, str(e)[:80])
box.close()

print("--- requests with odd contents to the mapping process")
ps, _ = packets(4.0)
m = Mapping(g1.core_config(), prefix=P); odom = Odom()
for p in ps[:12]: odom.write(p); m._next_background = 0; m.step()
r = Runner(m)
for q in ({"do": "goto"}, {"do": "goto", "x": "a", "y": 1}, {"do": "goto", "x": [1], "y": 1}, {"do": "goto", "x": None, "y": 1}, {"do": "save"}, {"do": "save", "path": 5}, {"do": "save", "path": ""}, {"do": "find"}, {"do": "find", "phrase": None}, {"do": "goto", "x": 1, "y": 1, "label": "x" * 5000}, {"do": "explore", "label": "x" * 5000}, {"do": None}, {}):
    a = say("mapping", q, 1.0); time.sleep(0.3)
    print("  ", {k: (v[:8] + f"... {len(v)}" if isinstance(v, str) and len(v) > 20 else v) for k, v in q.items()}, "->", str(a)[:110], "| process", "alive" if r.error is None else f"DEAD: {type(r.error).__name__}: {r.error}")
    if r.error is not None:
        r.end(); m.close(); m = Mapping(g1.core_config(), prefix=P)
        for p in ps[:12]: odom.write(p); m._next_background = 0; m.step()
        r = Runner(m)
r.end(); m.close(); odom.close()

print("--- a second instance on the same channels, then the first one ends")
a, ia = contract.slot("command", True, prefix=P), Inbox("control", P)
b, ib = contract.slot("command", True, prefix=P), Inbox("control", P)
link = Link("command", prefix=P, check=0.0)
b.write(np.ones(3), t=1.0, state="active"); print("  both run: reader gets", None if (x := link.read()) is None else x[0]["state"], "| socket file", os.path.exists(f"/dev/shm/{P}control.sock"))
a.close(); ia.close()
b.write(np.ones(3), t=2.0, state="active"); print("  first one closed: reader gets", link.read(), "| slot file", os.path.exists(f"/dev/shm/{P}command"), "| socket file", os.path.exists(f"/dev/shm/{P}control.sock"))
link.close(); b.close(); ib.close()

print("--- autosave that cannot be written")
m = Mapping(g1.core_config(), prefix=P, autosave="/proc/none/live", autosave_period=0.3); odom = Odom()
for p in ps[:12]: odom.write(p); m._next_background = 0; m.step()
time.sleep(0.5); err = io.StringIO()
with contextlib.redirect_stderr(err):
    for p in ps[12:20]: odom.write(p); m.step(); time.sleep(0.1)
    time.sleep(1.0)
r = Runner(m); s = say("mapping", {"do": "status"}); r.end()
print("  stderr:", err.getvalue().strip().splitlines()[-1:] , "\n  status mentions it:", any("save" in str(k) or "save" in str(v) for k, v in s.items()), "| keys", sorted(s), "\n  counters:", {k: m.lat.events(k) for k in ("autosave_failed",)})
m.close(); odom.close(); clean()
