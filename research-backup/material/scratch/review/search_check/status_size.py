"""Candidate E: from which number of log entries does the `status` answer of a search no longer get through? Real Inbox and ask over a Unix socket."""
import json
import os
import threading
import time

import numpy as np

from realtime.runtime.links import Inbox, ask

rows = [json.loads(q) for q in open("/tmp/claude-0/s/952302915169/scratchpad/fo/multi2.jsonl")]
n = [(len(r["log"]), len(json.dumps(r["log"])), r["time_s"]) for r in rows]
rate = [60 * a / t for a, _, t in n]
print("entries of the log per minute in the 38 stored simulation runs: p50", round(float(np.median(rate)), 1), "max", round(max(rate), 1), "| bytes per entry", round(sum(b for _, b, _ in n) / sum(a for a, _, _ in n)))
prefix = f"check{os.getpid()}_"
box, stop = Inbox("mapping", prefix) if Inbox.__init__.__code__.co_argcount > 2 else Inbox("mapping"), threading.Event()
state = {"n": 0}


def serve():
    while not stop.is_set():
        for q in box.poll():
            box.reply(q, {"ok": True, "search": {"log": [(123.45, "looking at 5.6 m of surface from (11.58, 10.08), 0.81 m/s, 44% seen")] * state["n"]}})
        time.sleep(0.002)


th = threading.Thread(target=serve)
th.start()
try:
    for k in (100, 400, 700, 750, 800, 2000, 3000):
        state["n"] = k
        try:
            r = ask("mapping", {"do": "status"}, 1.0, prefix)
            print(k, "entries -> answer with", len(r["search"]["log"]))
        except Exception as e:
            print(k, "entries ->", type(e).__name__, str(e)[:80])
finally:
    stop.set()
    th.join()
    box.close()
